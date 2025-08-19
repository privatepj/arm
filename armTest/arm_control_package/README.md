# Arm Control Package

基于ROS2框架的机械臂控制包，提供完整的机械臂控制功能，包括位置控制、抓手控制、操作序列执行和键盘遥控。

## 功能特性

### 🎯 核心功能
- **位置控制**: 支持预设位置和自定义位置控制
- **抓手控制**: 夹紧、松开和分步转动功能
- **操作序列**: 预定义的8步操作序列
- **键盘遥控**: 实时键盘控制机械臂
- **安全保护**: 位置验证和紧急停止功能

### 🔧 技术特点
- **模块化设计**: 清晰的代码结构和功能分离
- **配置驱动**: 所有参数可通过配置文件调整
- **实时控制**: 基于ROS2的实时通信
- **错误处理**: 完善的异常处理和错误恢复
- **代码质量**: 包含完整的测试和代码规范检查

## 项目结构

```
arm_control_package/
├── package.xml                    # ROS2包配置文件
├── setup.py                      # Python包安装配置
├── setup.cfg                     # setuptools配置
├── README.md                     # 项目说明文档
├── arm_control_package/          # 主要代码目录
│   ├── __init__.py              # Python包初始化文件
│   ├── config.py                # 配置文件
│   ├── arm_controller.py        # 机械臂控制器
│   ├── arm_sequence.py          # 操作序列执行器
│   └── arm_keyboard.py          # 键盘控制器
├── test/                        # 测试文件目录
│   ├── test_copyright.py        # 版权检查测试
│   ├── test_flake8.py           # 代码风格检查测试
│   └── test_pep257.py           # 文档风格检查测试
└── resource/                    # 资源文件目录
    └── arm_control_package      # 包资源文件
```

## 安装要求

### 系统要求
- Ubuntu 20.04 或更高版本
- Python 3.8 或更高版本
- ROS2 Foxy 或更高版本

### 依赖包
```bash
# ROS2相关
sudo apt install ros-foxy-rclpy ros-foxy-sensor-msgs ros-foxy-geometry-msgs ros-foxy-std-msgs

# Python依赖
pip install numpy

# 机械臂SDK（需要根据实际硬件安装）
# arm_ik_sdk
```

## 安装和构建

### 1. 克隆项目
```bash
cd ~/ros2_ws/src
git clone <repository_url> arm_control_package
```

### 2. 构建包
```bash
cd ~/ros2_ws
colcon build --packages-select arm_control_package
```

### 3. 安装依赖
```bash
source install/setup.bash
```

## 使用方法

### 1. 机械臂控制器
```bash
# 启动机械臂控制器节点
ros2 run arm_control_package arm_controller
```

### 2. 操作序列执行器
```bash
# 执行完整操作序列
ros2 run arm_control_package arm_sequence sequence

# 交互模式
ros2 run arm_control_package arm_sequence

# 执行单个操作
ros2 run arm_control_package arm_sequence "移动到A位置"
```

### 3. 键盘控制器
```bash
# 启动键盘控制
ros2 run arm_control_package arm_keyboard
```

## 配置说明

### 位置配置
在 `config.py` 中可以配置机械臂位置：

```python
ARM_POSITIONS = {
    'home': [0.15, 0.0, 0.13],      # 复位位置
    'A': [0.20, 0.05, 0.10],        # A位置
    'B': [0.25, 0.10, 0.08],        # B位置
    'C': [0.30, 0.15, 0.12]         # C位置
}
```

### 运动参数
```python
MOTION_CONFIG = {
    'default_pitch': 90.0,          # 默认俯仰角（度）
    'default_roll': 0.0,            # 默认滚转角（度）
    'move_duration': 1000,          # 移动持续时间（毫秒）
    'step_delay': 0.8,              # 分步转动延迟时间（秒）
    'step_angle': 15.0              # 分步转动角度（度）
}
```

### 抓手参数
```python
GRIPPER_CONFIG = {
    'close_value': -0.035,          # 夹紧时的抓手值
    'open_value': 0.800,            # 松开时的抓手值
    'action_duration': 500           # 抓手动作持续时间（毫秒）
}
```

## 操作序列

程序支持以下8步操作序列：

1. **复位位置** - 机械臂回到安全初始位置
2. **移动到A位置** - 移动到A点
3. **夹紧抓手** - 夹紧抓手准备抓取
4. **移动到B位置** - 移动到B点
5. **分步转动抓手90度** - 按照一停一顿的节奏转动抓手
6. **移动到C位置** - 移动到C点
7. **松开抓手** - 松开抓手释放物体
8. **复位到初始位置** - 回到安全位置

## 键盘控制

### 机械臂关节控制
```
1/q - 关节1正/反向转动
2/w - 关节2正/反向转动
3/e - 关节3正/反向转动
4/r - 关节4正/反向转动
5/t - 关节5正/反向转动
6/y - 关节6正/反向转动
```

### 位置控制
```
h - 回到home位置
a - 移动到A位置
b - 移动到B位置
c - 移动到C位置
```

### 抓手控制
```
g - 夹紧抓手
f - 松开抓手
r - 分步转动抓手90度
```

### 其他功能
```
+ - 增加移动速度
- - 减少移动速度
s - 设置精度
空格键 - 复位到当前位置
k - 强制停止
p - 显示位置信息
CTRL-C - 退出
```

## API参考

### ArmController类

#### 主要方法
- `move_to_position(position_name, pitch=None, roll=None, duration=None)` - 移动到指定位置
- `control_gripper(action, duration=None)` - 控制抓手
- `rotate_gripper_step_by_step(target_angle=90.0, step_angle=None, step_delay=None)` - 分步转动抓手
- `set_custom_position(name, x, y, z)` - 设置自定义位置
- `get_position_info()` - 获取位置信息
- `emergency_stop()` - 紧急停止

### ArmSequenceExecutor类

#### 主要方法
- `execute_operation_sequence()` - 执行完整操作序列
- `execute_single_operation(operation_name)` - 执行单个操作
- `list_operations()` - 列出所有操作

### ArmKeyboardController类

#### 主要方法
- `run_keyboard_control()` - 运行键盘控制循环
- `handle_joint_control(key)` - 处理关节控制
- `handle_position_control(key)` - 处理位置控制
- `handle_gripper_control(key)` - 处理抓手控制

## 测试

### 运行所有测试
```bash
cd ~/ros2_ws
colcon test --packages-select arm_control_package
```

### 运行特定测试
```bash
# 代码风格检查
colcon test --packages-select arm_control_package --test-result-files

# 查看测试结果
colcon test-result --verbose
```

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

## 贡献指南

1. Fork 项目
2. 创建功能分支 (`git checkout -b feature/AmazingFeature`)
3. 提交更改 (`git commit -m 'Add some AmazingFeature'`)
4. 推送到分支 (`git push origin feature/AmazingFeature`)
5. 打开 Pull Request

## 许可证

本项目基于 MIT 许可证开源。详见 [LICENSE](LICENSE) 文件。

## 联系方式

- 项目维护者: arm_control
- 邮箱: arm@example.com
- 项目地址: [GitHub Repository](https://github.com/your-repo/arm_control_package)

## 更新日志

### v1.0.0 (2024-01-01)
- 初始版本发布
- 实现基本的机械臂控制功能
- 添加操作序列执行器
- 实现键盘遥控功能
- 完善的安全保护机制 