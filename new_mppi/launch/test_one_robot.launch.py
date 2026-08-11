#!/usr/bin/env python3

import os
import json

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    SetEnvironmentVariable,
    TimerAction
)
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.conditions import IfCondition


def generate_launch_description():

    # =========================================================
    # 1. KHAI BÁO THÔNG SỐ VÀ ĐƯỜNG DẪN
    # =========================================================
    package_dir = get_package_share_directory('new_mppi')
    turtlebot3_model = 'waffle'
    robot_name = 'tb1'
    x_pose, y_pose = '-1.0', '-1.0'

    use_sim_time = LaunchConfiguration('use_sim_time')
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use Gazebo simulation time'
    )

    # Mặc định TẮT RViz tự động (default_value='false')
    enable_rviz = LaunchConfiguration('enable_rviz')
    declare_enable_rviz = DeclareLaunchArgument(
        'enable_rviz', default_value='false', description='Launch RViz automatically'
    )

    rviz_config_file = LaunchConfiguration('rviz_config_file')
    declare_rviz_config_file = DeclareLaunchArgument(
        'rviz_config_file',
        default_value=os.path.join(package_dir, 'rviz', 'multi_nav2_default_view.rviz'),
        description='RViz config file'
    )

    world = os.path.join(package_dir, 'worlds', 'new_1.world')
    map_yaml_file = os.path.join(package_dir, 'map', 'my_map.yaml')
    urdf = os.path.join(package_dir, 'urdf', f'turtlebot3_{turtlebot3_model}.urdf')
    robot_model_sdf = os.path.join(package_dir, 'models', f'turtlebot3_{turtlebot3_model}', 'model.sdf')
    params_file = os.path.join(package_dir, 'params', 'nav2_params.yaml')
    custom_bringup = os.path.join(package_dir, 'launch', 'nav2_bringup', 'bringup_launch.py')

    ld = LaunchDescription()
    ld.add_action(SetEnvironmentVariable('TURTLEBOT3_MODEL', turtlebot3_model))
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_enable_rviz)
    ld.add_action(declare_rviz_config_file)

    # =========================================================
    # 2. MỞ GAZEBO SIMULATION
    # =========================================================
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gzclient.launch.py')
        )
    )

    ld.add_action(gzserver)
    ld.add_action(gzclient)

    # =========================================================
    # 3. SPAWN 1 ROBOT (TB1)
    # =========================================================
    namespace = '/' + robot_name

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        name='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'publish_frequency': 10.0}],
        remappings=[('/tf', '/tf'), ('/tf_static', '/tf_static')],
        arguments=[urdf]
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-file', robot_model_sdf,
            '-entity', robot_name,
            '-robot_namespace', namespace,
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.01',
            '-Y', '0.0',
            '-unpause'
        ],
        output='screen'
    )

    ld.add_action(robot_state_publisher)
    ld.add_action(spawn_robot)

    # =========================================================
    # 4. CHẠY NAV2 CHO TB1
    # =========================================================
    bringup_tb1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(custom_bringup),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': 'True',
            'map': map_yaml_file,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
            'use_composition': 'False',
            'use_respawn': 'False',
            'log_level': 'info'
        }.items()
    )

    # =========================================================
    # 5. INITIAL POSE FOR AMCL
    # =========================================================
    pose_msg = {
        'header': {'stamp': {'sec': 0, 'nanosec': 0}, 'frame_id': 'map'},
        'pose': {
            'pose': {
                'position': {'x': float(x_pose), 'y': float(y_pose), 'z': 0.0},
                'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
            },
            'covariance': [
                0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.068
            ]
        }
    }

    initial_pose_cmd = ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub',
            '--rate', '1',
            '--times', '10',
            '--qos-reliability', 'reliable',
            namespace + '/initialpose',
            'geometry_msgs/msg/PoseWithCovarianceStamped',
            json.dumps(pose_msg)
        ],
        output='screen'
    )

    # =========================================================
    # 6. RVIZ2 (TÙY CHỌN - TẮT MẶC ĐỊNH)
    # =========================================================
    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'rviz_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'namespace': '',
            'use_namespace': 'False',
            'rviz_config': rviz_config_file
        }.items(),
        condition=IfCondition(enable_rviz)
    )

    # =========================================================
    # 7. QUY TRÌNH KÍCH HOẠT THEO THỜI GIAN (TIMING)
    # =========================================================
    # Bước C: Phát initialpose (Đợi 7s sau khi Nav2 bật để đảm bảo AMCL đã ACTIVE)
    step_c_initial_pose = TimerAction(period=7.0, actions=[initial_pose_cmd])

    # Bước B: Kích hoạt Nav2 và bước C (Đợi 5s sau khi Gazebo spawn xong)
    step_b_nav2 = TimerAction(
        period=5.0,
        actions=[bringup_tb1, step_c_initial_pose, rviz_cmd]
    )

    ld.add_action(step_b_nav2)

    return ld
