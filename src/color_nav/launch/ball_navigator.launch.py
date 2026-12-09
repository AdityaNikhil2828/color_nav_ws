from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='color_nav', executable='ball_navigator',
             name='ball_navigator', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])
