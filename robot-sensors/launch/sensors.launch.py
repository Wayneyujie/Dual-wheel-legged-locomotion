#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取包的共享目录
    pkg_share = get_package_share_directory('robot_sensors')
    
    # 参数文件路径
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')

    
    # 创建节点
    robot_sensors_node = Node(
        package='robot_sensors',
        executable='robot_sensors',
        name='robot_sensors',
        output='screen',
        parameters=[{"params": params_file}],
        # prefix='gdb -ex run --args ',
    )

    imu_node = Node(
        package='robot_sensors',
        executable='imu_node',
        name='imu_node',
        output='screen',
        parameters=[{"port": "/dev/ttyACM1"}],
        # prefix='gdb -ex run --args ',
    )

    static_transform_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='hesai_lidar_to_imu_static_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.05',
            '--roll', '0',
            '--pitch', '0',
            '--yaw', '1.5707963267948966',
            '--frame-id', 'imu_frame',
            '--child-frame-id', 'hesai_lidar'
        ],
        output='screen'
    )
    return LaunchDescription([
        robot_sensors_node,
        imu_node,
    ])