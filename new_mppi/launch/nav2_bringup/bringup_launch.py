#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import PushRosNamespace
from nav2_common.launch import RewrittenYaml


def generate_launch_description():

    # =========================================================
    # CUSTOM NAV2 BRINGUP DIRECTORY
    # =========================================================

    package_dir = get_package_share_directory(
        'new_mppi'
    )

    nav2_launch_dir = os.path.join(
        package_dir,
        'launch',
        'nav2_bringup'
    )

    # =========================================================
    # CONFIGURATIONS
    # =========================================================

    namespace = LaunchConfiguration(
        'namespace'
    )

    use_namespace = LaunchConfiguration(
        'use_namespace'
    )

    map_yaml_file = LaunchConfiguration(
        'map'
    )

    use_sim_time = LaunchConfiguration(
        'use_sim_time'
    )

    params_file = LaunchConfiguration(
        'params_file'
    )

    autostart = LaunchConfiguration(
        'autostart'
    )

    use_composition = LaunchConfiguration(
        'use_composition'
    )

    use_respawn = LaunchConfiguration(
        'use_respawn'
    )

    log_level = LaunchConfiguration(
        'log_level'
    )

    # =========================================================
    # PARAMETER REWRITE
    # =========================================================

    param_substitutions = {
        'use_sim_time': use_sim_time,
        'yaml_filename': map_yaml_file,
        'autostart': autostart,
        'height': '4.0',
        'width': '4.0'
    }

    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key='',
        param_rewrites=param_substitutions,
        convert_types=False
    )

    # =========================================================
    # TF
    # =========================================================

    # The namespace itself is applied by PushRosNamespace.
    #
    # /tb1/tf
    # /tb2/tf
    # ...
    #
    # =========================================================

    # =========================================================
    # ENVIRONMENT
    # =========================================================

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM',
        '1'
    )

    # =========================================================
    # ARGUMENTS
    # =========================================================

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace'
    )

    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace',
        default_value='false',
        description='Apply namespace to Nav2'
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        description='Full path to map YAML file'
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(
            package_dir,
            'params',
            'nav2_params.yaml'
        ),
        description='Nav2 parameter file'
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically start Nav2'
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition',
        default_value='False',
        description='Use composition'
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn',
        default_value='False',
        description='Respawn crashed nodes'
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Log level'
    )

    # =========================================================
    # LOCALIZATION
    #
    # Uses the local file in:
    # launch/nav2_bringup/localization_launch.py
    # =========================================================

    localization_cmd = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            os.path.join(
                nav2_launch_dir,
                'localization_launch.py'
            )
        ),

        launch_arguments={

            'namespace':
                namespace,

            'map':
                map_yaml_file,

            'use_sim_time':
                use_sim_time,

            'autostart':
                autostart,

            'params_file':
                configured_params,

            'use_composition':
                use_composition,

            'use_respawn':
                use_respawn,

            'container_name':
                'nav2_container',

            'log_level':
                log_level

        }.items()
    )

    # =========================================================
    # NAVIGATION
    #
    # Uses local custom navigation_launch.py
    # =========================================================

    navigation_cmd = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            os.path.join(
                nav2_launch_dir,
                'navigation_launch.py'
            )
        ),

        launch_arguments={

            'namespace':
                namespace,

            'use_sim_time':
                use_sim_time,

            'autostart':
                autostart,

            'params_file':
                configured_params,

            'use_composition':
                use_composition,

            'use_respawn':
                use_respawn,

            'container_name':
                'nav2_container',

            'log_level':
                log_level

        }.items()
    )

    # =========================================================
    # GROUP
    # =========================================================

    bringup_cmd_group = GroupAction(
        [

            PushRosNamespace(
                condition=IfCondition(
                    use_namespace
                ),
                namespace=namespace
            ),

            localization_cmd,

            navigation_cmd
        ]
    )

    # =========================================================
    # LAUNCH DESCRIPTION
    # =========================================================

    ld = LaunchDescription()

    ld.add_action(
        stdout_linebuf_envvar
    )

    ld.add_action(
        declare_namespace_cmd
    )

    ld.add_action(
        declare_use_namespace_cmd
    )

    ld.add_action(
        declare_map_yaml_cmd
    )

    ld.add_action(
        declare_use_sim_time_cmd
    )

    ld.add_action(
        declare_params_file_cmd
    )

    ld.add_action(
        declare_autostart_cmd
    )

    ld.add_action(
        declare_use_composition_cmd
    )

    ld.add_action(
        declare_use_respawn_cmd
    )

    ld.add_action(
        declare_log_level_cmd
    )

    ld.add_action(
        bringup_cmd_group
    )

    return ld
