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

    package_dir = get_package_share_directory('new_mppi')
    turtlebot3_model = 'waffle'

    robots = [
        {'name': 'tb1', 'x_pose': '-1.0', 'y_pose': '-1.0', 'z_pose': '0.01'},
        {'name': 'tb2', 'x_pose': '-1.0', 'y_pose': '1.0', 'z_pose': '0.01'},
        {'name': 'tb3', 'x_pose': '1.0', 'y_pose': '-1.0', 'z_pose': '0.01'},
        {'name': 'tb4', 'x_pose': '1.0', 'y_pose': '1.0', 'z_pose': '0.01'}
    ]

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

    world = os.path.join(package_dir, 'worlds', 'new_1.world')
    map_yaml_file = os.path.join(package_dir, 'map', 'my_map.yaml')
    urdf = os.path.join(package_dir, 'urdf', f'turtlebot3_{turtlebot3_model}.urdf')
    robot_model_sdf = os.path.join(package_dir, 'models', f'turtlebot3_{turtlebot3_model}', 'model.sdf')
    custom_bringup = os.path.join(package_dir, 'launch', 'nav2_bringup', 'bringup_launch.py')
    
    with open(urdf, 'r') as inf_file:
        robot_desc = inf_file.read()

    # Đọc nội dung SDF để bơm Prefix Frame ID cho từng Robot
    with open(robot_model_sdf, 'r') as sdf_file:
        sdf_content_base = sdf_file.read()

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

    ld = LaunchDescription()

    ld.add_action(SetEnvironmentVariable('TURTLEBOT3_MODEL', turtlebot3_model))
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_enable_rviz)
    ld.add_action(declare_rviz_config_file)
    ld.add_action(declare_params_file)

    ld.add_action(global_map_server)
    ld.add_action(global_map_lifecycle)
    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)

    # SPAWN ROBOTS WITH CUSTOM SDF NAMESPACE FRAMES
    robot_tf_remappings = []
    last_spawn_action = None

    for index, robot in enumerate(robots):
        namespace = robot['name']

        # Bơm tên Frame có namespace trực tiếp vào file SDF tạm
        sdf_custom = sdf_content_base.replace(
            '<odometry_frame>odom</odometry_frame>',
            f'<odometry_frame>{namespace}/odom</odometry_frame>'
        ).replace(
            '<robot_base_frame>base_footprint</robot_base_frame>',
            f'<robot_base_frame>{namespace}/base_footprint</robot_base_frame>'
        ).replace(
            '<frame_name>base_scan</frame_name>',
            f'<frame_name>{namespace}/base_scan</frame_name>'
        )
        

        tmp_sdf_path = f'/tmp/{namespace}_turtlebot3.sdf'
        with open(tmp_sdf_path, 'w') as tmp_file:
            tmp_file.write(sdf_custom)

        robot_state_publisher = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'publish_frequency': 10.0,
                'frame_prefix': namespace + '/',
                'robot_description': robot_desc
            }],
            remappings=robot_tf_remappings
        )

        spawn_arguments = [
            '-file', tmp_sdf_path,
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

    # Firing all 4 robots' full Nav2 stacks (~9 processes each) in the same
    # instant starves CPU/DDS discovery on startup and randomly crash-kills
    # a handful of nodes per robot (e.g. planner_server, which is why
    # global_costmap silently disappears for that robot). Stagger each
    # robot's bringup and let use_respawn restart anything that still dies.
    nav2_base_delay = 8.0
    nav2_stagger_delay = 5.0

    nav2_timers = []
    for index, robot in enumerate(robots):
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
                'use_respawn': 'True',
                'log_level': 'warn'
            }.items()
        )
        nav2_timers.append(
            TimerAction(
                period=nav2_base_delay + index * nav2_stagger_delay,
                actions=[bringup_robot]
            )
        )

    last_nav2_start = nav2_base_delay + (len(robots) - 1) * nav2_stagger_delay

    initial_pose_actions = []
    for robot in robots:
        namespace = robot['name']
        pose_msg = {
            'header': {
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

        initial_pose = ExecuteProcess(
            cmd=[
                'ros2', 'topic', 'pub',
                '--use-sim-time',
                '--rate', '5',
                '--times', '20',
                '--qos-reliability', 'reliable',
                '/' + namespace + '/initialpose',
                'geometry_msgs/msg/PoseWithCovarianceStamped',
                '{header: {frame_id: "map"}, pose: {pose: {position: {x: ' + str(robot['x_pose']) + ', y: ' + str(robot['y_pose']) + ', z: 0.0}, orientation: {w: 1.0}}}}'
            ],
            output='screen'
        )
        initial_pose_actions.append(initial_pose)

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

    start_initial_pose_timer = TimerAction(
        period=last_nav2_start + 12.0,
        actions=initial_pose_actions
    )

    start_rviz_timer = TimerAction(
        period=last_nav2_start + 0.0,
        actions=[rviz_cmd]
    )

    nav2_start_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=last_spawn_action,
            on_exit=[
                *nav2_timers,
                start_rviz_timer,
                start_initial_pose_timer
            ]
        )
    )

    ld.add_action(nav2_start_event)

    return ld
