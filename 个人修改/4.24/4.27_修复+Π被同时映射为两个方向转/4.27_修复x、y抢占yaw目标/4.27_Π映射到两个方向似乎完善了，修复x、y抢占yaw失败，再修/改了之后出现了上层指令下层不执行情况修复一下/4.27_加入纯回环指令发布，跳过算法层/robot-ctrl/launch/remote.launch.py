#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    audio_bridge_node = Node(
        package='robot_ctrl',
        executable='audio_bridge.py',
        name='audio_bridge_node',
        output='screen',
        parameters=[{
            'recv_port': 3000,
            'send_base_port': 5005,
        }],
    )

    robot_ctrl_node = Node(
        package='robot_ctrl',
        executable='remote_node',
        name='remote_node',
        output='screen',
        parameters=[{
            'stream_url': 'ws://10.24.99.217:7880',
            'server_uri': 'mqtt://10.24.99.217:1883',
            'debug_mqtt': True,
        }],
    )

    return LaunchDescription([
        audio_bridge_node,
        robot_ctrl_node,
    ])
