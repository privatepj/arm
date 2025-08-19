from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource, FrontendLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 声明一个参数，用于判断启动哪种相机
    camera_type_arg = DeclareLaunchArgument(
        'camera_type',
        default_value='usb',  # 默认值为 'usb'
        description='Type of camera to launch (depth or usb)'
    )

    # 获取深度相机和USB相机的launch文件路径
    depth_camera_launch_file = os.path.join(
        get_package_share_directory('astra_camera'),  # 替换为深度相机包名
        'launch',
        'dabai_dcw.launch.xml'  # 替换为深度相机的launch文件名
    )

    usb_camera_launch_file = os.path.join(
        get_package_share_directory('car_base'),  # 替换为USB相机包名
        'launch',
        'usb_camera.launch.py'  # 替换为USB相机的launch文件名
    )

    # 根据参数决定启动哪个相机节点
    depth_camera_launch = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(depth_camera_launch_file),
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration('camera_type'), "' == 'depth'"])
        )
    )

    usb_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(usb_camera_launch_file),
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration('camera_type'), "' == 'usb'"])
        )
    )

    # 创建LaunchDescription并添加动作
    return LaunchDescription([
        camera_type_arg,
        depth_camera_launch,
        usb_camera_launch,
    ])
