#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂控制运行脚本
简化版本，直接执行机械臂操作序列
"""

import sys
import time
from arm_control import ArmController
import rclpy

def main():
    """
    主运行函数
    """
    print("=== 机械臂控制程序启动 ===")
    print("程序将执行以下操作序列：")
    print("1. 复位位置")
    print("2. 移动到A位置")
    print("3. 夹紧抓手")
    print("4. 移动到B位置")
    print("5. 分步转动抓手90度")
    print("6. 移动到C位置")
    print("7. 松开抓手")
    print("8. 复位到初始位置")
    print()
    
    # 初始化ROS
    rclpy.init()
    
    try:
        # 创建机械臂控制器
        arm_controller = ArmController()
        
        # 等待初始化完成
        print("等待机械臂初始化...")
        time.sleep(3)
        
        # 显示位置信息
        print("\n当前定义的位置：")
        arm_controller.get_position_info()
        
        # 询问用户是否继续
        user_input = input("\n是否开始执行操作序列？(y/n): ")
        if user_input.lower() != 'y':
            print("用户取消操作")
            return
        
        print("\n开始执行操作序列...")
        
        # 执行操作序列
        success = arm_controller.execute_operation_sequence()
        
        if success:
            print("\n操作序列执行成功！")
        else:
            print("\n操作序列执行失败！")
        
        # 保持节点运行一段时间
        print("程序将在10秒后退出...")
        time.sleep(10)
        
    except KeyboardInterrupt:
        print("\n用户中断程序")
    except Exception as e:
        print(f"程序执行出错: {e}")
    finally:
        # 清理资源
        try:
            arm_controller.destroy_node()
        except:
            pass
        rclpy.shutdown()
        print("程序已退出")

if __name__ == '__main__':
    main() 