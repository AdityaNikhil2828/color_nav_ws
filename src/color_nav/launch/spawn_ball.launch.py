import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model = os.path.join(get_package_share_directory('color_nav'),
                         'models', 'red_ball', 'model.sdf')
    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='1.5'),
        DeclareLaunchArgument('y', default_value='0.5'),
        DeclareLaunchArgument('name', default_value='red_ball'),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            output='screen',
            arguments=['-entity', LaunchConfiguration('name'),
                       '-file', model,
                       '-x', LaunchConfiguration('x'),
                       '-y', LaunchConfiguration('y'),
                       '-z', '0.08'],
        ),
    ])
