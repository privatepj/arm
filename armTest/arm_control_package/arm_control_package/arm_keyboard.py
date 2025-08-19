#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂键盘控制程序
基于ROS2框架的机械臂键盘遥控
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
import sys, select, termios, tty
from threading import Lock
import time

# 导入机械臂控制器
from .arm_controller import ArmController
from .config import MOTION_CONFIG, GRIPPER_CONFIG

msg = """
机械臂键盘控制程序
---------------------------
机械臂关节控制:
   1    2    3   4   5   6
   q    w    e   r   t   y

位置控制:
   h - 回到home位置
   a - 移动到A位置
   b - 移动到B位置
   c - 移动到C位置

抓手控制:
   g - 夹紧抓手
   f - 松开抓手
   r - 分步转动抓手90度

速度控制:
   + - 增加移动速度
   - - 减少移动速度
   s - 设置精度

其他功能:
   空格键 - 复位到当前位置
   k - 强制停止
   p - 显示位置信息
   CTRL-C - 退出
"""

class ArmKeyboardController(Node):
    """
    机械臂键盘控制器节点
    """
    
    def __init__(self):
        """
        初始化键盘控制器
        """
        super().__init__('arm_keyboard_controller')
        
        # 创建机械臂控制器
        self.arm_controller = ArmController()
        
        # 控制参数
        self.precision = 0.03  # 默认精度(rad)
        self.speed_multiplier = 1.0  # 速度倍数
        
        # 关节角度限制
        self.joint_limits = {
            '1': (-2.33, 2.33),
            'q': (-2.33, 2.33),
            '2': (-1.57, 1.57),
            'w': (-1.57, 1.57),
            '3': (-2.33, 2.33),
            'e': (-2.33, 2.33),
            '4': (-1.57, 1.57),
            'r': (-1.57, 1.57),
            '5': (-2.33, 2.33),
            't': (-2.33, 2.33),
            '6': (-0.3, 1.1),
            'y': (-0.3, 1.1),
        }
        
        # 键值对应转动方向
        self.rotate_bindings = {
            '1': (1, 1),
            'q': (1, -1),
            '2': (2, 1),
            'w': (2, -1),
            '3': (3, 1),
            'e': (3, -1),
            '4': (4, 1),
            'r': (4, -1),
            '5': (5, 1),
            't': (5, -1),
            '6': (6, 1),
            'y': (6, -1)
        }
        
        # 位置控制绑定
        self.position_bindings = {
            'h': 'home',
            'a': 'A',
            'b': 'B',
            'c': 'C'
        }
        
        # 抓手控制绑定
        self.gripper_bindings = {
            'g': 'close',
            'f': 'open'
        }
        
        # 速度控制绑定
        self.speed_bindings = {
            '+': 1.1,
            '-': 0.9
        }
        
        # 精度控制绑定
        self.precision_bindings = {
            's': 0.01
        }
    
    def get_key(self, settings):
        """
        获取键盘输入
        """
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        return key
    
    def print_status(self):
        """
        打印当前状态
        """
        print(f"当前状态: 精度 {self.precision:.3f}, 速度倍数 {self.speed_multiplier:.1f}")
    
    def handle_joint_control(self, key):
        """
        处理关节控制
        """
        if key in self.rotate_bindings:
            joint_index, direction = self.rotate_bindings[key]
            self.get_logger().info(f"控制关节{joint_index}, 方向: {direction}")
            # 这里可以添加具体的关节控制逻辑
            return True
        return False
    
    def handle_position_control(self, key):
        """
        处理位置控制
        """
        if key in self.position_bindings:
            position_name = self.position_bindings[key]
            self.get_logger().info(f"移动到位置: {position_name}")
            return self.arm_controller.move_to_position(position_name)
        return False
    
    def handle_gripper_control(self, key):
        """
        处理抓手控制
        """
        if key in self.gripper_bindings:
            action = self.gripper_bindings[key]
            self.get_logger().info(f"抓手控制: {action}")
            return self.arm_controller.control_gripper(action)
        elif key == 'r':
            self.get_logger().info("分步转动抓手90度")
            return self.arm_controller.rotate_gripper_step_by_step(90.0)
        return False
    
    def handle_speed_control(self, key):
        """
        处理速度控制
        """
        if key in self.speed_bindings:
            multiplier = self.speed_bindings[key]
            self.speed_multiplier *= multiplier
            self.speed_multiplier = max(0.1, min(2.0, self.speed_multiplier))
            self.get_logger().info(f"速度倍数调整为: {self.speed_multiplier:.1f}")
            return True
        return False
    
    def handle_precision_control(self, key):
        """
        处理精度控制
        """
        if key in self.precision_bindings:
            delta = self.precision_bindings[key]
            new_precision = self.precision + delta
            if 0.01 <= new_precision <= 0.1:
                self.precision = new_precision
                self.get_logger().info(f"精度调整为: {self.precision:.3f}")
                return True
        return False
    
    def run_keyboard_control(self):
        """
        运行键盘控制循环
        """
        settings = termios.tcgetattr(sys.stdin)
        
        try:
            print(msg)
            self.print_status()
            
            while rclpy.ok():
                key = self.get_key(settings)
                
                if key == '\x03':  # CTRL-C
                    break
                elif key == ' ':  # 空格键
                    self.get_logger().info("复位到当前位置")
                    # 这里可以添加复位逻辑
                elif key == 'k':  # 强制停止
                    self.get_logger().info("强制停止")
                    self.arm_controller.emergency_stop()
                elif key == 'p':  # 显示位置信息
                    self.arm_controller.get_position_info()
                elif key == 'h':  # 帮助
                    print(msg)
                elif key:  # 其他按键
                    # 处理各种控制
                    if (self.handle_joint_control(key) or 
                        self.handle_position_control(key) or
                        self.handle_gripper_control(key) or
                        self.handle_speed_control(key) or
                        self.handle_precision_control(key)):
                        self.print_status()
                    else:
                        self.get_logger().info(f"未知按键: {key}")
                
                rclpy.spin_once(self, timeout_sec=0.01)
                
        except Exception as e:
            self.get_logger().error(f"键盘控制出错: {e}")
        finally:
            # 恢复终端设置
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            self.get_logger().info("键盘控制已关闭")


def main(args=None):
    """
    主函数
    """
    rclpy.init(args=args)
    keyboard_controller = ArmKeyboardController()
    
    try:
        # 等待初始化
        time.sleep(2)
        
        # 运行键盘控制
        keyboard_controller.run_keyboard_control()
        
    except KeyboardInterrupt:
        print("\n用户中断程序")
        keyboard_controller.arm_controller.emergency_stop()
    except Exception as e:
        print(f"程序执行出错: {e}")
        keyboard_controller.arm_controller.emergency_stop()
    finally:
        keyboard_controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main() 