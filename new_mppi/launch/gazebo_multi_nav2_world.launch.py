#!/usr/bin/env python3

import os
import json

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    ExecuteProcess,
    SetEnvironmentVariable,
    TimerAction
)
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition


def generate_launch_description():

    # =========================================================
    # PACKAGE & MODEL CONFIGURATION
    # =========================================================
    package_dir = get_package_share_directory('new_mppi')
    turtlebot3_model = 'waffle'

    robots = [
        {'name': 'tb1', 'x_pose': '-1.0', 'y_pose': '-1.0', 'z_pose': '0.01'},
        {'name': 'tb2', 'x_pose': '-1.0', 'y_pose': '1.0', 'z_pose': '0.01'},
        {'name': 'tb3', 'x_pose': '1.0', 'y_pose': '-1.0', 'z_pose': '0.01'},
        {'name': 'tb4', 'x_pose': '1.0', 'y_pose': '1.0', 'z_pose': '0.01'}
    ]

    # =========================================================
    # LAUNCH ARGUMENTS
    # =========================================================
    use_sim_time = LaunchConfiguration('use_sim_time')
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use Gazebo simulation time'
    )

    enable_rviz = LaunchConfiguration('enable_rviz')
    declare_enable_rviz = DeclareLaunchArgument(
        'enable_rviz', default_value='true', description='Launch global RViz for all robots'
    )

    rviz_config_file = LaunchConfiguration('rviz_config_file')
    declare_rviz_config_file = DeclareLaunchArgument(
        'rviz_config_file',
        default_value=os.path.join(package_dir, 'rviz', 'multi_nav2_default_view.rviz'),
        description='RViz config file'
    )

    params_file = LaunchConfiguration('nav_params_file')
    declare_params_file = DeclareLaunchArgument(
        'nav_params_file',
        default_value=os.path.join(package_dir, 'params', 'nav2_params.yaml'),
        description='Nav2 parameters'
    )

    # =========================================================
    # FILE PATHS
    # =========================================================
    world = os.path.join(package_dir, 'worlds', 'new_1.world')
    map_yaml_file = os.path.join(package_dir, 'map', 'my_map.yaml')
    urdf = os.path.join(package_dir, 'urdf', f'turtlebot3_{turtlebot3_model}.urdf')
    robot_model_sdf = os.path.join(package_dir, 'models', f'turtlebot3_{turtlebot3_model}', 'model.sdf')
    custom_bringup = os.path.join(package_dir, 'launch', 'nav2_bringup', 'bringup_launch.py')

    # =========================================================
    # GAZEBO SIMULATION
    # =========================================================
    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gzclient.launch.py')
        )
    )

    # =========================================================
    # GLOBAL MAP SERVER
    # =========================================================
    global_map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': map_yaml_file
        }]
    )

    global_map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_global_map',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server'],
            'bond_timeout': 0.0
        }]
    )

    # =========================================================
    # INITIALIZATION
    # =========================================================
    ld = LaunchDescription()

    ld.add_action(SetEnvironmentVariable('TURTLEBOT3_MODEL', turtlebot3_model))
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_enable_rviz)
    ld.add_action(declare_rviz_config_file)
    ld.add_action(declare_params_file)

    # Start Global Map
    ld.add_action(global_map_server)
    ld.add_action(global_map_lifecycle)

    # Start Gazebo World
    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)

    # =========================================================
    # SPAWN ROBOTS IN SEQUENTIAL ORDER
    # =========================================================
    robot_tf_remappings = [('tf', '/tf'), ('tf_static', '/tf_static')]
    last_spawn_action = None

    for index, robot in enumerate(robots):
        namespace = robot['name']

        robot_state_publisher = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'publish_frequency': 10.0,
                'frame_prefix': namespace + '/'
            }],
            remappings=robot_tf_remappings,
            arguments=[urdf]
        )

        spawn_arguments = [
            '-file', robot_model_sdf,
            '-entity', robot['name'],
            '-robot_namespace', namespace,
            '-x', robot['x_pose'],
            '-y', robot['y_pose'],
            '-z', robot['z_pose'],
            '-Y', '0.0'
        ]

        if index == 0:
            spawn_arguments.append('-unpause')

        spawn_robot = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=spawn_arguments,
            output='screen'
        )

        if last_spawn_action is None:
            ld.add_action(robot_state_publisher)
            ld.add_action(spawn_robot)
        else:
            spawn_next_robot = RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=last_spawn_action,
                    on_exit=[robot_state_publisher, spawn_robot]
                )
            )
            ld.add_action(spawn_next_robot)

        last_spawn_action = spawn_robot

    # =========================================================
    # NAV2 STACK FOR ALL 4 ROBOTS
    # =========================================================
    nav2_actions = []

    for robot in robots:
        namespace = robot['name']

        bringup_robot = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(custom_bringup),
            launch_arguments={
                'namespace': namespace,
                'use_namespace': 'True',
                'map': map_yaml_file,
                'map_server': 'False',
                'params_file': params_file,
                'use_sim_time': use_sim_time,
                'autostart': 'true',
                'use_composition': 'False',
                'use_respawn': 'False',
                'log_level': 'warn'
            }.items()
        )
        nav2_actions.append(bringup_robot)

    # =========================================================
    # INITIAL POSES (TĂNG TẦN SỐ VÀ TỐC ĐỘ BẮN)
    # =========================================================
    initial_pose_actions = []

    for robot in robots:
        namespace = robot['name']

        pose_msg = {
            'header': {
                'stamp': {'sec': 0, 'nanosec': 0},
                'frame_id': 'map'
            },
            'pose': {
                'pose': {
                    'position': {
                        'x': float(robot['x_pose']),
                        'y': float(robot['y_pose']),
                        'z': 0.0
                    },
                    'orientation': {
                        'x': 0.0,
                        'y': 0.0,
                        'z': 0.0,
                        'w': 1.0
                    }
                },
                'covariance': [
                    0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0685389
                ]
            }
        }

        # Bắn tin với tần số 5Hz trong 3 giây (15 lần) để đảm bảo AMCL nhận được
        initial_pose = ExecuteProcess(
            cmd=[
                'ros2', 'topic', 'pub',
                '--rate', '5',
                '--times', '15',
                '--qos-reliability', 'reliable',
                namespace + '/initialpose',
                'geometry_msgs/msg/PoseWithCovarianceStamped',
                json.dumps(pose_msg)
            ],
            output='screen'
        )
        initial_pose_actions.append(initial_pose)

    # =========================================================
    # RVIZ LAUNCH
    # =========================================================
    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_dir, 'launch', 'nav2_bringup', 'rviz_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'namespace': '',
            'use_namespace': 'False',
            'rviz_config': rviz_config_file,
            'log_level': 'warn'
        }.items(),
        condition=IfCondition(enable_rviz)
    )

    # =========================================================
    # TIMED SEQUENCING (PHẲNG HÓA CHUỖI THỜI GIAN)
    # =========================================================
    
    # 1. Sau khi Gazebo spawn xong 4 robot -> Chờ 5.0s rồi bật Nav2
    start_nav2_timer = TimerAction(
        period=5.0,
        actions=nav2_actions
    )

    # 2. Chờ Nav2 khởi chạy và AMCL lên Active (12.0s kể từ spawn) -> Bắn Initial Pose
    start_initial_pose_timer = TimerAction(
        period=12.0,
        actions=initial_pose_actions
    )

    # 3. Mở RViz2 song song khi Nav2 bắt đầu khởi tạo (8.0s)
    start_rviz_timer = TimerAction(
        period=8.0,
        actions=[rviz_cmd]
    )

    nav2_start_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=last_spawn_action,
            on_exit=[
                start_nav2_timer,
                start_rviz_timer,
                start_initial_pose_timer
            ]
        )
    )

    ld.add_action(nav2_start_event)

    return ld
