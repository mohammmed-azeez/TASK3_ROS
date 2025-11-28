from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='nav_package',
            executable='nav_node',
            name='navigation_node',
            output='screen',
            parameters=[{'use_sim_time': True}]
        ),
        Node(
            package='eye_package',
            executable='eye_node',
            name='vision_node',
            output='screen',
            parameters=[{'use_sim_time': True}]
        ),
    ])
