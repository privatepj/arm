from setuptools import setup

package_name = 'arm_control_package'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='arm_control',
    maintainer_email='arm@example.com',
    description='ROS2 arm control package for robotic arm operations',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_controller = arm_control_package.arm_controller:main',
            'arm_sequence = arm_control_package.arm_sequence:main',
            'arm_keyboard = arm_control_package.arm_keyboard:main',
        ],
    },
) 