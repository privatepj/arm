#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂操作序列执行器
执行预定义的操作序列
"""

import rclpy
from rclpy.node import Node
import time
import sys

from .arm_controller import ArmController
from .config import MOTION_CONFIG

class ArmSequenceExecutor(Node):
    """
    机械臂操作序列执行器节点
    """
    
    def __init__(self):
        """
        初始化序列执行器
        """
        super().__init__('arm_sequence_executor')
        
        # 创建机械臂控制器
        self.arm_controller = ArmController()
        
        # 操作序列定义
        self.operation_sequence = [
            {
                'name': '复位位置',
                'action': 'move_to_position',
                'args': ['home'],
                'description': '机械臂回到安全初始位置'
            },
            {
                'name': '移动到A位置',
                'action': 'move_to_position',
                'args': ['A'],
                'description': '移动到A点'
            },
            {
                'name': '夹紧抓手',
                'action': 'control_gripper',
                'args': ['close'],
                'description': '夹紧抓手准备抓取'
            },
            {
                'name': '移动到B位置',
                'action': 'move_to_position',
                'args': ['B'],
                'description': '移动到B点'
            },
            {
                'name': '分步转动抓手90度',
                'action': 'rotate_gripper_step_by_step',
                'args': [90.0],
                'description': '按照一停一顿的节奏转动抓手'
            },
            {
                'name': '移动到C位置',
                'action': 'move_to_position',
                'args': ['C'],
                'description': '移动到C点'
            },
            {
                'name': '松开抓手',
                'action': 'control_gripper',
                'args': ['open'],
                'description': '松开抓手释放物体'
            },
            {
                'name': '复位到初始位置',
                'action': 'move_to_position',
                'args': ['home'],
                'description': '回到安全位置'
            }
        ]
    
    def execute_operation_sequence(self):
        """
        执行完整的操作序列
        """
        self.get_logger().info("开始执行机械臂操作序列")
        
        try:
            for i, operation in enumerate(self.operation_sequence, 1):
                self.get_logger().info(f"=== 步骤{i}: {operation['name']} ===")
                self.get_logger().info(f"描述: {operation['description']}")
                
                # 执行操作
                action_method = getattr(self.arm_controller, operation['action'])
                success = action_method(*operation['args'])
                
                if not success:
                    self.get_logger().error(f"步骤{i}执行失败: {operation['name']}")
                    return False
                
                # 等待一段时间再执行下一步
                time.sleep(1.0)
            
            self.get_logger().info("=== 操作序列执行完成 ===")
            return True
            
        except Exception as e:
            self.get_logger().error(f"操作序列执行失败: {e}")
            return False
    
    def execute_single_operation(self, operation_name):
        """
        执行单个操作
        
        Args:
            operation_name: 操作名称
        """
        for operation in self.operation_sequence:
            if operation['name'] == operation_name:
                self.get_logger().info(f"执行操作: {operation['name']}")
                action_method = getattr(self.arm_controller, operation['action'])
                success = action_method(*operation['args'])
                
                if success:
                    self.get_logger().info(f"操作 {operation['name']} 执行成功")
                else:
                    self.get_logger().error(f"操作 {operation['name']} 执行失败")
                return success
        
        self.get_logger().error(f"未找到操作: {operation_name}")
        return False
    
    def list_operations(self):
        """
        列出所有可用的操作
        """
        self.get_logger().info("可用的操作:")
        for i, operation in enumerate(self.operation_sequence, 1):
            self.get_logger().info(f"  {i}. {operation['name']} - {operation['description']}")
    
    def emergency_stop(self):
        """
        紧急停止
        """
        self.get_logger().warning("执行紧急停止")
        self.arm_controller.emergency_stop()


def main(args=None):
    """
    主函数
    """
    rclpy.init(args=args)
    sequence_executor = ArmSequenceExecutor()
    
    try:
        # 等待初始化
        time.sleep(2)
        
        # 显示操作列表
        sequence_executor.list_operations()
        
        # 检查命令行参数
        if len(sys.argv) > 1:
            if sys.argv[1] == 'sequence':
                # 执行完整序列
                success = sequence_executor.execute_operation_sequence()
                if success:
                    print("操作序列执行成功！")
                else:
                    print("操作序列执行失败！")
            else:
                # 执行单个操作
                operation_name = sys.argv[1]
                sequence_executor.execute_single_operation(operation_name)
        else:
            # 交互模式
            print("=== 机械臂操作序列执行器 ===")
            print("可用命令:")
            print("  sequence - 执行完整操作序列")
            print("  list - 列出所有操作")
            print("  <操作名称> - 执行单个操作")
            print("  quit - 退出")
            
            while rclpy.ok():
                try:
                    command = input("\n请输入命令: ").strip()
                    
                    if command == 'quit':
                        break
                    elif command == 'sequence':
                        success = sequence_executor.execute_operation_sequence()
                        if success:
                            print("操作序列执行成功！")
                        else:
                            print("操作序列执行失败！")
                    elif command == 'list':
                        sequence_executor.list_operations()
                    else:
                        sequence_executor.execute_single_operation(command)
                        
                except KeyboardInterrupt:
                    break
                except Exception as e:
                    print(f"命令执行出错: {e}")
        
        # 保持节点运行
        rclpy.spin(sequence_executor)
        
    except KeyboardInterrupt:
        print("\n用户中断程序")
        sequence_executor.emergency_stop()
    except Exception as e:
        print(f"程序执行出错: {e}")
        sequence_executor.emergency_stop()
    finally:
        sequence_executor.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main() 