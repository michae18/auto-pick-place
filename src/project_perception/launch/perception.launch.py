from launch import LaunchDescription
from launch_ros.actions import Node


def detector(camera):
    return Node(package='project_perception', executable='cube_detector', name=f'{camera}_cube_detector',
                parameters=[{'camera': camera, 'cube_size': 0.05, 'use_sim_time': True}], output='screen')


def generate_launch_description():
    return LaunchDescription([detector('body_camera'), detector('wrist_camera')])
