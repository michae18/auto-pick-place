import os

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit

from launch.conditions import IfCondition

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)

from launch.substitutions import (
    Command,
    LaunchConfiguration,
    FindExecutable,
)

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import (
    get_package_share_directory,
)


def generate_launch_description():

    # ========================================
    # 1. 디렉터리 경로 설정
    # ========================================

    home = os.path.expanduser('~')

    workspace = os.path.join(
        home, 'study_model_ws'
    )

    description_path = get_package_share_directory(
        'project_description'
    )

    gazebo_path = get_package_share_directory(
        'project_gazebo'
    )

    bringup_path = get_package_share_directory(
        'project_bringup'
    )

    ros_gz_sim_path = get_package_share_directory(
        'ros_gz_sim'
    )
    
    warehouse_path = os.path.join(
        workspace,
        'map',
        'easynav_playgrounds',
        'playground_summit',
        'easynav_playground_summit_worlds'
    )

    world_path = os.path.join(
        gazebo_path,
        'worlds',
        'small_warehouse.world'
    )

    xacro_path = os.path.join(
        description_path,
        'urdf',
        'base.urdf.xacro'
    )

    bridge_config = os.path.join(
        bringup_path,
        'config',
        'bridge.yaml'
    )

    rviz_config = os.path.join(
        bringup_path,
        'rviz',
        'warehouse.rviz'
    )

    # ========================================
    # 2. Launch 실행 옵션
    # ========================================

    use_rviz = LaunchConfiguration('rviz')
    use_rqt = LaunchConfiguration('rqt')

    spawn_x = LaunchConfiguration('x')
    spawn_y = LaunchConfiguration('y')
    spawn_z = LaunchConfiguration('z')
    spawn_yaw = LaunchConfiguration('yaw')

    # ========================================
    # 3. Gazebo 환경변수
    # ========================================

    resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.pathsep.join([
            os.path.join(warehouse_path, 'models'),
            warehouse_path,
            gazebo_path,
            os.environ.get('GZ_SIM_RESOURCE_PATH', '')
        ])
    )

    # ========================================
    # 4. Xacro -> URDF 변환
    # ========================================

    robot_description = Command([
        FindExecutable(name='xacro'),
        ' ',
        xacro_path
    ])

    # ========================================
    # 5. Gazebo 실행
    # ========================================

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_path,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': ['-r -v 3 ', world_path]
        }.items()
    )

    # ========================================
    # 6. Robot State Publisher
    # ========================================

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(
                robot_description,
                value_type=str
            ),
            'use_sim_time': True
        }]
    )

    # ========================================
    # 7. Gazebo Robot Spawn
    # ========================================

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_robot',
        output='screen',
        arguments=[
            '-world', 'warehouse',
            '-name', 'project_bot',
            '-topic', 'robot_description',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', spawn_z,
            '-Y', spawn_yaw
        ]
    )

    # ========================================
    # 8. ROS-Gazebo Bridge
    # ========================================

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True
        }]
    )

    # ========================================
    # 9. RViz2
    # ========================================

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{
            'use_sim_time': True
        }],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    fov = Node(
        package='sensor_sim',
        executable='camera_fov',
        parameters=[{
            'use_sim_time' : True
        }],
        output = 'screen'
    )

    # ========================================
    # 10. RQT Image View
    # ========================================

    rqt = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='rqt_image_view',
        condition=IfCondition(use_rqt),
        output='screen'
    )

    # ========================================
    # 10-1. 팔 제어기 실행 (ros2_control)
    #   로봇 스폰이 끝나야 gz_ros2_control의 controller_manager가 생김
    #   → 스폰 종료 후 joint_state_broadcaster → 그다음 팔/그리퍼 제어기
    # ========================================
    def spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager'],
            output='screen',
        )

    joint_state_broadcaster = spawner('joint_state_broadcaster')
    arm_controller = spawner('arm_controller')
    gripper_controller = spawner('gripper_controller')

    start_broadcaster = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot, on_exit=[joint_state_broadcaster])
    )
    start_arm_controllers = RegisterEventHandler(
        OnProcessExit(target_action=joint_state_broadcaster, on_exit=[arm_controller, gripper_controller])
    )

    # ========================================
    # 11. move to project_teleop ( 주행 + 팔 관절 움직임)
    # ========================================
    teleop = Node(
        package='project_teleop',
        executable='keyboard_teleop',
        name = 'keyboard_teleop',
        output = 'screen',
        prefix='gnome-terminal --',
        condition=IfCondition(LaunchConfiguration('teleop')),   # 팔 부분은 다음 단계에서 새 제어기에 맞게 수정
    )
    # ========================================
    # 11. LaunchDescription 반환
    # ========================================

    return LaunchDescription([

        DeclareLaunchArgument(
            'rviz', default_value='true'
        ),

        DeclareLaunchArgument(
            'rqt', default_value='true'
        ),

        DeclareLaunchArgument(
            'x', default_value='0.0'
        ),

        DeclareLaunchArgument(
            'y', default_value='0.0'
        ),

        DeclareLaunchArgument(
            'z', default_value='0.02'
        ),

        DeclareLaunchArgument(
            'yaw', default_value='0.0'
        ),

        DeclareLaunchArgument(
            'teleop', default_value='true'
        ),

        resource_path,

        gazebo,

        robot_state_publisher,

        spawn_robot,

        start_broadcaster,

        start_arm_controllers,

        bridge,

        rviz,

        fov,

        rqt,
        
        teleop,
    ])
