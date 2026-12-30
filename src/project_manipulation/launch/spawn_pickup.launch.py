"""받침대 + 상자 스폰 (Gazebo가 켜져 있을 때)
ros2 launch project_manipulation spawn_pickup.launch.py stand_x:=1.5 stand_y:=0.3
floor_z: 로봇/물체가 실제로 서는 바닥 높이. `gz model -m project_bot -p`의 z 값과 같게 (지금 world는 약 0.034)
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

STAND_H = 0.40


def generate_launch_description():
    objects = os.path.join(get_package_share_directory('project_description'), 'urdf', 'objects')
    x, y, fz = LaunchConfiguration('stand_x'), LaunchConfiguration('stand_y'), LaunchConfiguration('floor_z')

    def spawn(name, xacro_file, z):
        return Node(package='ros_gz_sim', executable='create', output='screen', arguments=[
            '-world', 'warehouse', '-name', name,
            '-string', Command([FindExecutable(name='xacro'), ' ', os.path.join(objects, xacro_file)]),
            '-x', x, '-y', y, '-z', z])

    stand = spawn('pickup_stand', 'pickup_stand.xacro', fz)
    box = spawn('pickup_box', 'pickup_box.xacro', PythonExpression([fz, f' + {STAND_H} + 0.002']))
    return LaunchDescription([
        DeclareLaunchArgument('stand_x', default_value='1.5'),
        DeclareLaunchArgument('stand_y', default_value='0.3'),
        DeclareLaunchArgument('floor_z', default_value='0.034'),
        stand,
        TimerAction(period=2.0, actions=[box]),     # 받침대가 먼저 생긴 뒤 그 위에 올림
    ])
