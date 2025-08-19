#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂键盘控制程序 - 详细注释版本
基于ROS2框架的机械臂键盘遥控，支持关节控制和底盘移动

程序设计主要思路：
1. 实时键盘输入处理 - 使用非阻塞方式读取键盘输入
2. 关节状态管理 - 订阅关节状态，维护当前和目标关节角度
3. 键盘映射系统 - 将按键映射到具体的控制动作
4. 平滑运动控制 - 实现渐进式速度变化，避免突变
5. 安全限制保护 - 关节角度限制，防止机械臂损坏
6. 多模式支持 - 支持全向移动和普通移动模式
7. 状态发布 - 实时发布关节状态和速度命令
"""

import rclpy  # ROS2 Python客户端库
from rclpy.node import Node  # ROS2节点基类
from sensor_msgs.msg import JointState  # 关节状态消息类型
from geometry_msgs.msg import Twist  # 速度消息类型
import sys, select, termios, tty  # 终端和键盘输入相关模块
from threading import Lock  # 线程锁，用于保护共享数据
import time  # 时间相关功能

# 用户操作说明界面
msg = """
Control Your Robot!
---------------------------
Moving around:                    # 底盘移动控制
   u    i    o                    # 前进左转 前进 前进右转
   j    k    l                    # 左转 停止 右转
   m    ,    .                    # 后退左转 后退 后退右转

Moving arm:                       # 机械臂关节控制
   1    2    3   4   5   6        # 关节1-6正向控制
   q    w    e   r   t   y        # 关节1-6反向控制

a/z : increase/decrease max speeds by 10%    # 增加/减少最大速度10%
s/x : increase/decrease only linear speed by 10%  # 增加/减少线速度10%
d/c : increase/decrease precision by 0.05    # 增加/减少精度0.05
space key : reset                             # 空格键：复位到当前位置
k : force stop                                # k键：强制停止
f : special position                          # f键：特殊位置
anything else : stop smoothly                 # 其他键：平滑停止
b : switch to OmniMode/CommonMode             # b键：切换全向/普通模式
precision is not less than or equal to zero   # 精度不能小于等于零
CTRL-C to quit                                # CTRL-C退出
"""

Omni = 0  # 全向移动模式标志，0=普通模式，1=全向模式
precision = 0.03  # 默认精度(弧度)，控制关节转动的步长

# 各关节的角度限制，防止机械臂超出安全范围
joint_limits = {
    '1': (-2.33, 2.33),  # 关节1角度范围：-2.33到2.33弧度
    'q': (-2.33, 2.33),  # 关节1反向控制，角度范围相同
    '2': (-1.57, 1.57),  # 关节2角度范围：-1.57到1.57弧度（约±90度）
    'w': (-1.57, 1.57),  # 关节2反向控制
    '3': (-2.33, 2.33),  # 关节3角度范围
    'e': (-2.33, 2.33),  # 关节3反向控制
    '4': (-1.57, 1.57),  # 关节4角度范围
    'r': (-1.57, 1.57),  # 关节4反向控制
    '5': (-2.33, 2.33),  # 关节5角度范围
    't': (-2.33, 2.33),  # 关节5反向控制
    '6': (-0.3, 1.1),    # 关节6角度范围（抓手关节，范围较小）
    'y': (-0.3, 1.1),    # 关节6反向控制
}

# 键值对应转动方向映射表
# 格式：(关节索引, 转动方向) - 1表示正向，-1表示反向
rotateBindings = {
    '1': (1, 1),   # 按键1：关节1正向转动
    'q': (1, -1),  # 按键q：关节1反向转动
    '2': (2, 1),   # 按键2：关节2正向转动
    'w': (2, -1),  # 按键w：关节2反向转动
    '3': (3, 1),   # 按键3：关节3正向转动
    'e': (3, -1),  # 按键e：关节3反向转动
    '4': (4, 1),   # 按键4：关节4正向转动
    'r': (4, -1),  # 按键r：关节4反向转动
    '5': (5, 1),   # 按键5：关节5正向转动
    't': (5, -1),  # 按键t：关节5反向转动
    '6': (6, 1),   # 按键6：关节6正向转动
    'y': (6, -1)   # 按键y：关节6反向转动
}

# 键值对应精度增量映射表
precisionBindings = {
    'd': 0.01,   # 按键d：增加精度0.01弧度
    'c': -0.01   # 按键c：减少精度0.01弧度
}

# 键值对应移动/转向方向映射表
# 格式：(线速度方向, 角速度方向)
moveBindings = {
    'i': (1, 0),   # 按键i：前进（线速度+1，角速度0）
    'o': (1, -1),  # 按键o：前进右转（线速度+1，角速度-1）
    'j': (0, 1),   # 按键j：左转（线速度0，角速度+1）
    'l': (0, -1),  # 按键l：右转（线速度0，角速度-1）
    'u': (1, 1),   # 按键u：前进左转（线速度+1，角速度+1）
    ',': (-1, 0),  # 按键,：后退（线速度-1，角速度0）
    '.': (-1, 1),  # 按键.：后退右转（线速度-1，角速度+1）
    'm': (-1, -1)  # 按键m：后退左转（线速度-1，角速度-1）
}

# 键值对应速度增量映射表
# 格式：(线速度倍数, 角速度倍数)
speedBindings = {
    'a': (1.1, 1),   # 按键a：线速度和角速度都增加10%
    'z': (0.9, 1),   # 按键z：线速度和角速度都减少10%
    's': (1, 1.1),   # 按键s：只增加线速度10%
    'x': (1, 0.9)    # 按键x：只减少线速度10%
}

# 全局变量：当前关节状态和目标关节状态
current_joints = None  # 当前关节角度数组
joints_target = None   # 目标关节角度数组
current_joints_lock = Lock()  # 当前关节状态的线程锁
joints_target_lock = Lock()   # 目标关节状态的线程锁

def joint_states_callback(msg):
    """
    关节状态回调函数
    订阅/joint_states话题，更新当前关节角度
    
    Args:
        msg: JointState消息，包含关节名称和角度信息
    """
    global current_joints, joints_target  # 声明全局变量
    names = msg.name      # 获取关节名称列表
    positions = msg.position  # 获取关节角度列表
    new_joints = [0.0] * 6   # 初始化新的关节角度数组
    
    # 遍历所有关节，根据关节名称更新对应位置
    for i in range(len(names)):
        name = names[i]  # 当前关节名称
        if name == 'arm_0_joint':      # 关节1
            new_joints[0] = positions[i]
        elif name == 'arm_1_joint':    # 关节2
            new_joints[1] = positions[i]
        elif name == 'arm_2_joint':    # 关节3
            new_joints[2] = positions[i]
        elif name == 'arm_3_joint':    # 关节4
            new_joints[3] = positions[i]
        elif name == 'arm_4_joint':    # 关节5
            new_joints[4] = positions[i]
        elif name == 'arm_5_1_joint':  # 关节6（抓手关节）
            new_joints[5] = positions[i]
    
    # 使用线程锁保护共享数据更新
    with current_joints_lock:
        current_joints = new_joints

def getKey(settings):
    """
    获取键盘输入的非阻塞函数
    
    Args:
        settings: 终端设置参数
        
    Returns:
        str: 读取到的按键字符，如果没有输入则返回空字符串
    """
    tty.setraw(sys.stdin.fileno())  # 设置终端为原始模式，禁用缓冲
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)  # 非阻塞等待输入，超时0.1秒
    if rlist:  # 如果有输入
        key = sys.stdin.read(1)  # 读取一个字符
    else:
        key = ''  # 没有输入则返回空字符串
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)  # 恢复终端设置
    return key

def prec(speed, turn, precision):
    """
    格式化显示当前控制参数
    
    Args:
        speed: 当前线速度
        turn: 当前角速度
        precision: 当前精度
        
    Returns:
        str: 格式化的状态字符串
    """
    return f"currently:\tspeed {speed}\tturn {turn}\tprecision {precision} "

def main(args=None):
    """
    主函数：初始化ROS2节点并运行键盘控制循环
    """
    rclpy.init(args=args)  # 初始化ROS2客户端库
    node = Node('arm_teleop')  # 创建ROS2节点，名称为'arm_teleop'
    
    # 创建发布者 - 用于发布控制命令
    pub_arm = node.create_publisher(JointState, '/arm_states', 5)  # 发布关节状态到/arm_states话题
    pub_vel = node.create_publisher(Twist, '/cmd_vel', 5)  # 发布速度命令到/cmd_vel话题
    
    # 创建订阅者 - 用于接收关节状态反馈
    sub_joint = node.create_subscription(
        JointState,           # 消息类型
        '/joint_states',      # 话题名称
        joint_states_callback, # 回调函数
        10                    # 队列大小
    )
    
    global current_joints, joints_target  # 声明全局变量
    
    # 等待直到接收到初始关节状态
    node.get_logger().info("Waiting for initial joint states...")
    while current_joints is None and rclpy.ok():  # 循环等待直到收到关节状态
        rclpy.spin_once(node, timeout_sec=0.1)  # 处理一次ROS事件，超时0.1秒
    
    # 初始化目标关节状态为当前关节状态
    with current_joints_lock:  # 使用线程锁保护数据访问
        joints_target = list(current_joints)  # 复制当前关节状态作为目标状态
    
    # 创建并发布初始关节状态消息
    jointState = JointState()  # 创建关节状态消息对象
    jointState.header.stamp = node.get_clock().now().to_msg()  # 设置时间戳
    jointState.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]  # 设置关节名称
    with joints_target_lock:  # 使用线程锁保护数据访问
        jointState.position = joints_target  # 设置关节角度
    pub_arm.publish(jointState)  # 发布关节状态消息
    
    # 初始化控制参数
    precision = 0.03  # 精度
    speed = 0.2       # 线速度
    turn = 1          # 角速度
    x = 0             # 当前线速度方向
    th = 0            # 当前角速度方向
    count = 0         # 计数器，用于平滑停止
    target_speed = 0      # 目标线速度
    target_turn = 0       # 目标角速度
    target_HorizonMove = 0 # 目标横向移动速度
    control_speed = 0      # 当前控制线速度
    control_turn = 0       # 当前控制角速度
    control_HorizonMove = 0 # 当前控制横向移动速度
    Omni = 0               # 全向模式标志
    twist = Twist()        # 创建速度消息对象
    
    settings = termios.tcgetattr(sys.stdin)  # 保存当前终端设置
    
    try:
        print(msg)  # 显示操作说明
        print(prec(speed, turn, precision))  # 显示当前参数状态
        
        # 主控制循环
        while rclpy.ok():  # 当ROS2系统正常运行时
            key = getKey(settings)  # 获取键盘输入
            
            # 模式切换：全向模式/普通模式
            if key == 'b':
                Omni = ~Omni  # 切换模式标志（0变1，1变0）
                if Omni:
                    print("Switch to OmniMode")  # 切换到全向模式
                    moveBindings['.'] = [-1, -1]  # 修改按键映射
                    moveBindings['m'] = [-1, 1]
                else:
                    print("Switch to CommonMode")  # 切换到普通模式
                    moveBindings['.'] = [-1, 1]    # 恢复按键映射
                    moveBindings['m'] = [-1, -1]
            
            # 处理移动控制按键
            if key in moveBindings.keys():
                x = moveBindings[key][0]   # 设置线速度方向
                th = moveBindings[key][1]  # 设置角速度方向
                count = 0                  # 重置计数器
            # 处理速度调节按键
            elif key in speedBindings.keys():
                speed = speed * speedBindings[key][0]  # 调整线速度
                turn = turn * speedBindings[key][1]    # 调整角速度
                count = 0                              # 重置计数器
                print(prec(speed, turn, precision))    # 显示新参数
            # 处理强制停止按键
            elif key == 'k':
                x = 0                    # 清零线速度方向
                th = 0                   # 清零角速度方向
                control_speed = 0        # 清零控制线速度
                control_turn = 0         # 清零控制角速度
                control_HorizonMove = 0  # 清零控制横向速度
                count = 0                # 重置计数器
            # 处理关节控制按键
            elif key in rotateBindings.keys():
                count = 0  # 重置计数器
                joint_index = rotateBindings[key][0] - 1  # 获取关节索引（从0开始）
                with joints_target_lock:  # 使用线程锁保护数据访问
                    # 计算新的关节角度
                    joint_value = joints_target[joint_index] + precision * rotateBindings[key][1]
                    key_name = key  # 按键名称
                    lower_limit, upper_limit = joint_limits[key_name]  # 获取关节角度限制
                    # 应用角度限制
                    if joint_value > upper_limit:
                        joint_value = upper_limit
                    elif joint_value < lower_limit:
                        joint_value = lower_limit
                    joints_target[joint_index] = joint_value  # 更新目标关节角度
            # 处理精度调节按键
            elif key in precisionBindings.keys():
                count = 0  # 重置计数器
                new_precision = precision + precisionBindings[key]  # 计算新精度
                if 0 < new_precision <= 0.1:  # 检查精度范围
                    precision = new_precision
                print(prec(speed, turn, precision))  # 显示新精度
            # 处理退出按键（CTRL-C）
            elif key == '\x03':
                break  # 退出主循环
            # 处理复位按键（空格键）
            elif key == ' ':
                with current_joints_lock, joints_target_lock:  # 同时使用两个锁
                    if current_joints is not None:
                        joints_target[:] = current_joints[:]  # 将目标状态重置为当前状态
                count = 0  # 重置计数器
            # 处理其他按键（平滑停止）
            else:
                count += 1  # 增加计数器
                if count > 4:  # 如果连续4次没有有效按键
                    x = 0   # 清零线速度方向
                    th = 0  # 清零角速度方向
            
            # 计算目标速度
            target_speed = speed * x           # 目标线速度
            target_turn = turn * th            # 目标角速度
            target_HorizonMove = speed * th    # 目标横向移动速度
            
            # 平滑线速度控制（渐进式变化）
            if target_speed > control_speed:
                control_speed = min(target_speed, control_speed + 0.1)  # 逐渐增加
            elif target_speed < control_speed:
                control_speed = max(target_speed, control_speed - 0.1)  # 逐渐减少
            else:
                control_speed = target_speed  # 直接设置
            
            # 平滑角速度控制（渐进式变化）
            if target_turn > control_turn:
                control_turn = min(target_turn, control_turn + 0.5)  # 逐渐增加
            elif target_turn < control_turn:
                control_turn = max(target_turn, control_turn - 0.5)  # 逐渐减少
            else:
                control_turn = target_turn  # 直接设置
            
            # 平滑横向移动速度控制
            if target_HorizonMove > control_HorizonMove:
                control_HorizonMove = min(target_HorizonMove, control_HorizonMove + 0.1)
            elif target_HorizonMove < control_HorizonMove:
                control_HorizonMove = max(target_HorizonMove, control_HorizonMove - 0.1)
            else:
                control_HorizonMove = target_HorizonMove
            
            # 根据模式设置速度消息
            if Omni == 0:  # 普通模式
                twist.linear.x = float(control_speed)   # 设置线速度X分量
                twist.linear.y = 0.0                    # 线速度Y分量为0
                twist.linear.z = 0.0                    # 线速度Z分量为0
                twist.angular.x = 0.0                   # 角速度X分量为0
                twist.angular.y = 0.0                   # 角速度Y分量为0
                twist.angular.z = float(control_turn)   # 设置角速度Z分量
            else:  # 全向模式
                twist.linear.x = float(control_speed)      # 设置线速度X分量
                twist.linear.y = float(control_HorizonMove) # 设置线速度Y分量（横向移动）
                twist.linear.z = 0.0                       # 线速度Z分量为0
                twist.angular.x = 0.0                      # 角速度X分量为0
                twist.angular.y = 0.0                      # 角速度Y分量为0
                twist.angular.z = 0.0                      # 角速度Z分量为0
            
            pub_vel.publish(twist)  # 发布速度命令
            
            # 更新并发布关节状态
            jointState.header.stamp = node.get_clock().now().to_msg()  # 更新时间戳
            with joints_target_lock:  # 使用线程锁保护数据访问
                jointState.position = joints_target  # 更新关节角度
            pub_arm.publish(jointState)  # 发布关节状态
            
            rclpy.spin_once(node, timeout_sec=0.01)  # 处理ROS事件，超时0.01秒

    except Exception as e:
        print(e)  # 打印异常信息
    
    finally:
        # 清理工作：停止所有运动
        twist.linear.x = 0.0   # 清零线速度
        twist.linear.y = 0.0
        twist.linear.z = 0.0
        twist.angular.x = 0.0  # 清零角速度
        twist.angular.y = 0.0
        twist.angular.z = 0.0
        pub_vel.publish(twist)  # 发布停止命令
        
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)  # 恢复终端设置
        node.destroy_node()  # 销毁ROS2节点
        rclpy.shutdown()     # 关闭ROS2客户端
        print("Keyboard control off")  # 显示退出信息

# 程序入口点
if __name__ == '__main__':
    main()  # 调用主函数 