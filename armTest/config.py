#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂控制配置文件
定义机械臂的位置参数和运行配置
"""

# 机械臂位置配置（单位：米）
ARM_POSITIONS = {
    'home': [0.15, 0.0, 0.13],      # 复位位置
    'A': [0.20, 0.05, 0.10],        # A位置
    'B': [0.25, 0.10, 0.08],        # B位置
    'C': [0.30, 0.15, 0.12]         # C位置
}

# 抓手控制参数
GRIPPER_CONFIG = {
    'close_value': -0.035,          # 夹紧时的抓手值
    'open_value': 0.800,            # 松开时的抓手值
    'action_duration': 500           # 抓手动作持续时间（毫秒）
}

# 运动参数
MOTION_CONFIG = {
    'default_pitch': 90.0,          # 默认俯仰角（度）
    'default_roll': 0.0,            # 默认滚转角（度）
    'move_duration': 1000,          # 移动持续时间（毫秒）
    'step_delay': 0.8,              # 分步转动延迟时间（秒）
    'step_angle': 15.0              # 分步转动角度（度）
}

# 安全参数
SAFETY_CONFIG = {
    'max_height': 0.20,             # 最大安全高度（米）
    'min_height': 0.05,             # 最小安全高度（米）
    'emergency_stop_delay': 0.1     # 紧急停止延迟（秒）
}

# 调试配置
DEBUG_CONFIG = {
    'enable_logging': True,         # 启用日志记录
    'log_level': 'INFO',            # 日志级别
    'show_position_info': True      # 显示位置信息
}

# 自定义位置配置（可根据实际需要添加）
CUSTOM_POSITIONS = {
    # 'pickup': [0.18, 0.02, 0.08],   # 拾取位置
    # 'place': [0.28, 0.12, 0.10],    # 放置位置
    # 'inspect': [0.22, 0.08, 0.15]   # 检查位置
}

def get_position(name):
    """
    获取指定名称的位置坐标
    
    Args:
        name: 位置名称
        
    Returns:
        list: [x, y, z] 坐标列表，如果位置不存在则返回None
    """
    if name in ARM_POSITIONS:
        return ARM_POSITIONS[name]
    elif name in CUSTOM_POSITIONS:
        return CUSTOM_POSITIONS[name]
    else:
        return None

def add_custom_position(name, x, y, z):
    """
    添加自定义位置
    
    Args:
        name: 位置名称
        x, y, z: 坐标值
    """
    CUSTOM_POSITIONS[name] = [x, y, z]

def get_all_positions():
    """
    获取所有位置配置
    
    Returns:
        dict: 包含所有位置的字典
    """
    all_positions = ARM_POSITIONS.copy()
    all_positions.update(CUSTOM_POSITIONS)
    return all_positions

def validate_position(x, y, z):
    """
    验证位置坐标是否在安全范围内
    
    Args:
        x, y, z: 坐标值
        
    Returns:
        bool: 是否在安全范围内
    """
    if z < SAFETY_CONFIG['min_height'] or z > SAFETY_CONFIG['max_height']:
        return False
    return True 