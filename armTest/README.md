# 机械臂控制程序

基于ROS2框架的机械臂控制程序，支持复位、移动、夹紧、转动等操作。

## 文件说明

- `arm_control.py` - 主要的机械臂控制程序
- `config.py` - 配置文件，包含位置参数和运行配置
- `run_arm_control.py` - 简化的运行脚本
- `README.md` - 使用说明文档

## 功能特性

### 基本操作
1. **复位位置** - 机械臂回到安全初始位置
2. **移动到指定位置** - 支持A、B、C三个预设位置
3. **抓手控制** - 夹紧和松开抓手
4. **分步转动** - 按照一停一顿的节奏转动抓手

### 安全特性
- 位置验证和安全范围检查
- 紧急停止功能
- 运动状态监控
- 错误处理和异常恢复

## 安装要求

### 系统要求
- Ubuntu 20.04 或更高版本
- Python 3.8 或更高版本
- ROS2 Foxy 或更高版本

### 依赖包
```bash
# ROS2相关
sudo apt install ros-foxy-rclpy ros-foxy-sensor-msgs ros-foxy-geometry-msgs

# Python依赖
pip install numpy opencv-python

# 机械臂SDK（需要根据实际硬件安装）
# arm_ik_sdk
```

## 使用方法

### 1. 直接运行完整序列
```bash
cd armTest
python3 run_arm_control.py
```

### 2. 运行主控制程序
```bash
cd armTest
python3 arm_control.py
```

### 3. 在Python中导入使用
```python
from arm_control import ArmController
import rclpy

# 初始化ROS
rclpy.init()

# 创建控制器
controller = ArmController()

# 执行单个操作
controller.move_to_position('A')
controller.control_gripper('close')
controller.rotate_gripper_step_by_step(90.0)

# 执行完整序列
controller.execute_operation_sequence()
```

## 位置配置

### 默认位置
- `home`: [0.15, 0.0, 0.13] - 复位位置
- `A`: [0.20, 0.05, 0.10] - A位置
- `B`: [0.25, 0.10, 0.08] - B位置
- `C`: [0.30, 0.15, 0.12] - C位置

### 自定义位置
可以通过修改 `config.py` 文件或使用 `set_custom_position()` 方法添加自定义位置：

```python
# 添加自定义位置
controller.set_custom_position('pickup', 0.18, 0.02, 0.08)
controller.move_to_position('pickup')
```

## 操作序列

程序会按以下顺序执行操作：

1. **复位位置** - 机械臂回到安全初始位置
2. **移动到A位置** - 移动到A点
3. **夹紧抓手** - 夹紧抓手准备抓取
4. **移动到B位置** - 移动到B点
5. **分步转动抓手90度** - 按照一停一顿的节奏转动抓手
6. **移动到C位置** - 移动到C点
7. **松开抓手** - 松开抓手释放物体
8. **复位到初始位置** - 回到安全位置

## 参数调整

### 运动参数
在 `config.py` 中可以调整以下参数：
- `move_duration`: 移动持续时间（毫秒）
- `step_delay`: 分步转动延迟时间（秒）
- `step_angle`: 分步转动角度（度）

### 安全参数
- `max_height`: 最大安全高度（米）
- `min_height`: 最小安全高度（米）

### 抓手参数
- `close_value`: 夹紧时的抓手值
- `open_value`: 松开时的抓手值

## 故障排除

### 常见问题

1. **机械臂控制器初始化失败**
   - 检查机械臂硬件连接
   - 确认SDK安装正确
   - 检查权限设置

2. **位置移动失败**
   - 检查位置坐标是否在安全范围内
   - 确认机械臂当前状态
   - 检查是否有障碍物

3. **抓手控制异常**
   - 检查抓手硬件连接
   - 确认抓手参数设置正确
   - 检查抓手是否卡住

### 调试模式
启用调试日志：
```python
# 在config.py中设置
DEBUG_CONFIG['enable_logging'] = True
DEBUG_CONFIG['log_level'] = 'DEBUG'
```

## 安全注意事项

1. **运行前检查**
   - 确保机械臂周围无障碍物
   - 检查所有连接线缆
   - 确认紧急停止按钮可用

2. **运行中监控**
   - 保持机械臂在视线范围内
   - 注意异常声音或振动
   - 准备随时按紧急停止

3. **紧急情况**
   - 立即按紧急停止按钮
   - 切断电源
   - 检查机械臂状态

## 许可证

本项目基于MIT许可证开源。

## 联系方式

如有问题或建议，请联系开发团队。 