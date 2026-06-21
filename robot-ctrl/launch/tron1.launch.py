#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取包的共享目录
    pkg_share = get_package_share_directory('robot_ctrl')
    
    # 参数文件路径
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')

    
    # 创建节点
    robot_ctrl_node = Node(
        package='robot_ctrl',
        executable='tron1_node',
        name='tron1_node',
        output='screen',
        parameters=[params_file],
        # prefix='gdb -ex run --args ',
    )

    return LaunchDescription([
        robot_ctrl_node
    ])