from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Define the path to the YAML parameter file
    param_file_path = os.path.join(
        get_package_share_directory('robot_planner'),
        'cfg',
        'map_param.yaml'
    )

    # Create the node with the parameter file
    map_node = Node(
        package='robot_planner',
        executable='map_node',
        name='map_node',
        output='screen',
        parameters=[param_file_path]
    )

    planner_node = Node(
        package='robot_planner',
        executable='planner_node',
        name='planner_node',
        output='screen',
    )
    return LaunchDescription([
        map_node,
        planner_node
    ])