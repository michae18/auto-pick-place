"""한 번에 실행: Gazebo + 로봇 + 인식 2개 + 미션 노드 + 큐브 스폰
사용: ros2 launch project_manipulation pick_demo.launch.py cube_x:=1.2 cube_y:=0.2
그다음: ros2 service call /mission std_srvs/srv/Trigger
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup = get_package_share_directory('project_bringup')
    perception = get_package_share_directory('project_perception')
    cube_sdf = os.path.join(get_package_share_directory('project_gazebo'), 'models', 'red_cube_3cm', 'model.sdf')

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'warehouse_robot.launch.py')),
        launch_arguments={'teleop': 'false'}.items())   # 키보드 노드가 /cmd_vel을 덮어쓰지 않게

    spawn_cube = ExecuteProcess(cmd=[
        'ros2', 'run', 'ros_gz_sim', 'create', '-world', 'warehouse', '-name', 'cube', '-file', cube_sdf,
        '-x', LaunchConfiguration('cube_x'), '-y', LaunchConfiguration('cube_y'), '-z', '0.016'], output='screen')

    detectors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(perception, 'launch', 'perception.launch.py')))

    mission = Node(package='project_manipulation', executable='pick_mission', output='screen',
                   parameters=[os.path.join(get_package_share_directory('project_manipulation'), 'config', 'pick_mission.yaml'),
                               {'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('cube_x', default_value='1.2'),
        DeclareLaunchArgument('cube_y', default_value='0.2'),
        robot,
        TimerAction(period=8.0, actions=[spawn_cube]),          # Gazebo가 다 뜬 뒤에
        TimerAction(period=10.0, actions=[detectors, mission]),
    ])
