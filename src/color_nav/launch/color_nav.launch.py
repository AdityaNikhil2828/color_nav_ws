from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='color_nav',
            executable='color_search',
            name='color_search_node',
            output='screen',
            # Wall-clock time is used inside the node, so sim time is optional.
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ),
    ])
