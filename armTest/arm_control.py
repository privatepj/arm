#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂控制程序
基于ROS2框架的机械臂控制，支持复位、移动、夹紧、转动等操作
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
import time
import threading
import math
import numpy as np

# 导入机械臂控制SDK和运动学模型
try:
    import arm_ik_sdk
    from arm_ik_sdk import Kinematics
except ImportError:
    print("警告: 无法导入arm_ik_sdk，请确保已正确安装")

class ArmController(Node):
    """
    机械臂控制器节点
    提供机械臂的基本控制功能
    """
    
    def __init__(self):
        """
        节点初始化函数：设置ROS通信和机械臂控制参数
        """
        super().__init__('arm_controller')
        
        # 机械臂状态变量
        self.moving = False          # 机械臂运动状态标志
        self.joints = [0.0, 0.0, 0.0, 0.0, 0.0]  # 关节角度存储
        self.pose = Pose()           # 末端位姿消息
        
        # 位置定义（可根据实际需要调整）
        self.positions = {
            'home': [0.15, 0.0, 0.13],      # 复位位置
            'A': [0.20, 0.05, 0.10],        # A位置
            'B': [0.25, 0.10, 0.08],        # B位置
            'C': [0.30, 0.15, 0.12]         # C位置
        }
        
        # 初始化机械臂运动学模型
        try:
            self.Kinematics = Kinematics.DoF5_ARM_Kinematics()
        except:
            self.get_logger().warning("无法初始化运动学模型")
            self.Kinematics = None
        
        # 订阅关节状态话题（获取机械臂当前关节角度）
        self.arm_joint_states = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_states_callback,
            10
        )
        
        # 初始化机械臂控制SDK
        try:
            self.Arm_controller = arm_ik_sdk.ArmControl()
            time.sleep(3)
            self.get_logger().info("机械臂控制器初始化成功")
        except Exception as e:
            self.get_logger().error(f"机械臂控制器初始化失败: {e}")
            self.Arm_controller = None
    
    def joint_states_callback(self, states):
        """
        关节状态回调函数：更新机械臂关节角度
        """
        try:
            self.joints[0] = states.position[4]  # 关节1角度
            self.joints[1] = states.position[5]  # 关节2角度
            self.joints[2] = states.position[6]  # 关节3角度
            self.joints[3] = states.position[7]  # 关节4角度
            self.joints[4] = states.position[8]  # 关节5角度
        except IndexError:
            self.get_logger().warning("关节状态数据不完整")
    
    def get_current_pose(self):
        """
        计算并返回机械臂末端执行器的位姿
        """
        if self.Kinematics is None:
            self.get_logger().warning("运动学模型未初始化")
            return self.pose
        
        try:
            # 调用运动学模型进行正向运动学计算
            position, orientation = self.Kinematics.get_forwardKinematics(self.joints, radians=True)
            
            # 更新位姿消息中的位置部分
            self.pose.position.x = position[0]
            self.pose.position.y = position[1]
            self.pose.position.z = position[2]
            
            # 更新位姿消息中的姿态部分（四元数）
            self.pose.orientation.w = orientation[0]
            self.pose.orientation.x = orientation[1]
            self.pose.orientation.y = orientation[2]
            self.pose.orientation.z = orientation[3]
            
            return self.pose
        except Exception as e:
            self.get_logger().error(f"获取当前位姿失败: {e}")
            return self.pose
    
    def move_to_position(self, position_name, pitch=90.0, roll=0.0, duration=1000):
        """
        移动到指定位置
        
        Args:
            position_name: 位置名称 ('home', 'A', 'B', 'C')
            pitch: 俯仰角（度）
            roll: 滚转角（度）
            duration: 运动持续时间（毫秒）
        """
        if self.Arm_controller is None:
            self.get_logger().error("机械臂控制器未初始化")
            return False
        
        if position_name not in self.positions:
            self.get_logger().error(f"未知位置: {position_name}")
            return False
        
        try:
            position = self.positions[position_name]
            self.get_logger().info(f"移动到位置 {position_name}: {position}")
            
            self.moving = True
            self.Arm_controller.move_arm(position, pitch=pitch, roll=roll, duration=duration)
            time.sleep(duration / 1000.0 + 0.5)  # 等待运动完成
            self.moving = False
            
            self.get_logger().info(f"已到达位置 {position_name}")
            return True
            
        except Exception as e:
            self.get_logger().error(f"移动到位置 {position_name} 失败: {e}")
            self.moving = False
            return False
    
    def control_gripper(self, action, duration=500):
        """
        控制抓手
        
        Args:
            action: 'close' 夹紧, 'open' 松开
            duration: 动作持续时间（毫秒）
        """
        if self.Arm_controller is None:
            self.get_logger().error("机械臂控制器未初始化")
            return False
        
        try:
            if action == 'close':
                self.get_logger().info("夹紧抓手")
                self.Arm_controller.move_arm([0, 0, 0], hand=-0.035, duration=duration)
            elif action == 'open':
                self.get_logger().info("松开抓手")
                self.Arm_controller.move_arm([0, 0, 0], hand=0.800, duration=duration)
            else:
                self.get_logger().error(f"未知的抓手动作: {action}")
                return False
            
            time.sleep(duration / 1000.0 + 0.2)
            self.get_logger().info(f"抓手{action}完成")
            return True
            
        except Exception as e:
            self.get_logger().error(f"抓手控制失败: {e}")
            return False
    
    def rotate_gripper_step_by_step(self, target_angle=90.0, step_angle=10.0, step_delay=0.5):
        """
        按照一停一顿的节奏转动抓手
        
        Args:
            target_angle: 目标转动角度（度）
            step_angle: 每步转动角度（度）
            step_delay: 每步之间的延迟时间（秒）
        """
        if self.Arm_controller is None:
            self.get_logger().error("机械臂控制器未初始化")
            return False
        
        try:
            self.get_logger().info(f"开始分步转动抓手，目标角度: {target_angle}度")
            
            # 计算需要转动的步数
            steps = int(abs(target_angle) / step_angle)
            if target_angle < 0:
                step_angle = -step_angle
            
            current_angle = 0.0
            
            for i in range(steps):
                current_angle += step_angle
                self.get_logger().info(f"第 {i+1} 步: 转动到 {current_angle:.1f}度")
                
                # 获取当前位置
                current_pose = self.get_current_pose()
                x, y, z = current_pose.position.x, current_pose.position.y, current_pose.position.z
                
                # 转动抓手
                self.Arm_controller.move_arm([x, y, z], roll=current_angle, duration=300)
                time.sleep(step_delay)
            
            # 最后一步调整到精确角度
            if abs(current_angle - target_angle) > 0.1:
                current_pose = self.get_current_pose()
                x, y, z = current_pose.position.x, current_pose.position.y, current_pose.position.z
                self.Arm_controller.move_arm([x, y, z], roll=target_angle, duration=300)
                time.sleep(step_delay)
            
            self.get_logger().info(f"抓手转动完成，最终角度: {target_angle}度")
            return True
            
        except Exception as e:
            self.get_logger().error(f"抓手转动失败: {e}")
            return False
    
    def execute_operation_sequence(self):
        """
        执行完整的操作序列
        """
        self.get_logger().info("开始执行机械臂操作序列")
        
        try:
            # 1. 复位位置
            self.get_logger().info("=== 步骤1: 复位位置 ===")
            if not self.move_to_position('home'):
                return False
            time.sleep(1.0)
            
            # 2. 移动到A位置
            self.get_logger().info("=== 步骤2: 移动到A位置 ===")
            if not self.move_to_position('A'):
                return False
            time.sleep(1.0)
            
            # 3. 夹紧抓手
            self.get_logger().info("=== 步骤3: 夹紧抓手 ===")
            if not self.control_gripper('close'):
                return False
            time.sleep(1.0)
            
            # 4. 移动到B位置
            self.get_logger().info("=== 步骤4: 移动到B位置 ===")
            if not self.move_to_position('B'):
                return False
            time.sleep(1.0)
            
            # 5. 按照一停一顿的节奏转动抓手90度
            self.get_logger().info("=== 步骤5: 分步转动抓手90度 ===")
            if not self.rotate_gripper_step_by_step(90.0, 15.0, 0.8):
                return False
            time.sleep(1.0)
            
            # 6. 移动到C位置
            self.get_logger().info("=== 步骤6: 移动到C位置 ===")
            if not self.move_to_position('C'):
                return False
            time.sleep(1.0)
            
            # 7. 松开抓手
            self.get_logger().info("=== 步骤7: 松开抓手 ===")
            if not self.control_gripper('open'):
                return False
            time.sleep(1.0)
            
            # 8. 复位到初始位置
            self.get_logger().info("=== 步骤8: 复位到初始位置 ===")
            if not self.move_to_position('home'):
                return False
            
            self.get_logger().info("=== 操作序列执行完成 ===")
            return True
            
        except Exception as e:
            self.get_logger().error(f"操作序列执行失败: {e}")
            return False
    
    def set_custom_position(self, name, x, y, z):
        """
        设置自定义位置
        
        Args:
            name: 位置名称
            x, y, z: 坐标值
        """
        self.positions[name] = [x, y, z]
        self.get_logger().info(f"已设置位置 {name}: [{x}, {y}, {z}]")
    
    def get_position_info(self):
        """
        获取所有位置信息
        """
        self.get_logger().info("当前定义的位置:")
        for name, pos in self.positions.items():
            self.get_logger().info(f"  {name}: {pos}")
    
    def emergency_stop(self):
        """
        紧急停止
        """
        self.get_logger().warning("执行紧急停止")
        self.moving = False
        # 这里可以添加紧急停止的具体实现
        self.get_logger().info("紧急停止完成")


def main(args=None):
    """
    主函数：初始化ROS节点并启动事件循环
    """
    rclpy.init(args=args)
    arm_controller = ArmController()
    
    try:
        # 等待机械臂初始化
        time.sleep(2)
        
        # 显示位置信息
        arm_controller.get_position_info()
        
        # 执行操作序列
        success = arm_controller.execute_operation_sequence()
        
        if success:
            print("操作序列执行成功！")
        else:
            print("操作序列执行失败！")
        
        # 保持节点运行
        rclpy.spin(arm_controller)
        
    except KeyboardInterrupt:
        print("\n用户中断程序")
        arm_controller.emergency_stop()
    except Exception as e:
        print(f"程序执行出错: {e}")
        arm_controller.emergency_stop()
    finally:
        arm_controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main() 