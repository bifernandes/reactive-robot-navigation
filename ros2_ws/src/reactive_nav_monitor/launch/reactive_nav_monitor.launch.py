#!/usr/bin/env python3
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                             GroupAction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    pkg_share = get_package_share_directory('reactive_nav_monitor')
    config_simulation_path = os.path.join(
        get_package_share_directory('reactive_nav_sim'),
        'config', 'config_simulation.yaml')
    with open(config_simulation_path) as f:
        config_simulation = yaml.safe_load(f)
    goal_tolerance_default = str(float(config_simulation['goal_tolerance']))
    
    workspace_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(pkg_share))))
    clean_environment_script = os.path.join(workspace_root, 'clean_environment.sh')

    usar_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='true para abrir o rviz junto com o monitoramento')

    robot_namespace_arg = DeclareLaunchArgument(
        'robot_namespace', default_value='a200_0000',
        description='namespace do husky (tem que bater com o robot_namespace '
                     'usado em reactive_nav_sim.launch.py, de onde vem o tf)')

    world_arg = DeclareLaunchArgument(
        'world', default_value='',
        description='nome do mundo (sem extensao .sdf, mesmo usado em '
                     'reactive_nav_sim.launch.py) de onde o '
                     'obstacle_zone_visualizer le a geometria dos obstaculos')

    mode_arg = DeclareLaunchArgument(
        'mode', default_value='sil',
        description='sil ou hil -- identifica a configuracao do episodio '
                     'nos CSVs gravados pelo episode_monitor_node')

    episode_id_arg = DeclareLaunchArgument(
        'episode_id', default_value='',
        description='id do episodio; vazio gera um id automatico '
                     '(mode_world_timestamp)')

    output_dir_arg = DeclareLaunchArgument(
        'output_dir', default_value=os.path.expanduser('~/reactive_nav_episodes'),
        description='diretorio onde o episode_monitor_node grava os CSVs')

    goal_world_x_arg = DeclareLaunchArgument(
        'goal_world_x', default_value='0.0',
        description='coordenada x (world frame) do objetivo da navegacao')

    goal_world_y_arg = DeclareLaunchArgument(
        'goal_world_y', default_value='0.0',
        description='coordenada y (world frame) do objetivo da navegacao')

    goal_tolerance_arg = DeclareLaunchArgument(
        'goal_tolerance', default_value=goal_tolerance_default,
        description='raio (m) de chegada ao objetivo usado pelos nos de '
                     'monitoramento (episode_monitor_node, '
                     'ground_truth_validator) default vem de '
                     'config_simulation.yaml (reactive_nav_sim); '
                     'deliberadamente maior que o AT_GOAL_THRESHOLD real do '
                     'controlador, para o monitor sinalizar sucesso um '
                     'pouco antes de o robo fisicamente parar')

    episode_monitor_node = Node(
        package='reactive_nav_monitor',
        executable='episode_monitor_node',
        name='episode_monitor_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'mode': LaunchConfiguration('mode'),
            'world': LaunchConfiguration('world'),
            'episode_id': LaunchConfiguration('episode_id'),
            'output_dir': LaunchConfiguration('output_dir'),
            'goal_world_x': LaunchConfiguration('goal_world_x'),
            'goal_world_y': LaunchConfiguration('goal_world_y'),
            'goal_tolerance': LaunchConfiguration('goal_tolerance'),
        }],
    )

    trajectory_visualizer_node = Node(
        package='reactive_nav_monitor',
        executable='trajectory_visualizer',
        name='trajectory_visualizer',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    ground_truth_validator_node = Node(
        package='reactive_nav_monitor',
        executable='ground_truth_validator',
        name='ground_truth_validator_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'goal_tolerance': LaunchConfiguration('goal_tolerance'),
        }],
    )

    obstacle_zone_visualizer_node = Node(
        package='reactive_nav_monitor',
        executable='obstacle_zone_visualizer',
        name='obstacle_zone_visualizer',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'world': LaunchConfiguration('world'),
        }],
    )

    resource_monitor_node = Node(
        package='reactive_nav_monitor',
        executable='resource_monitor_node',
        name='resource_monitor_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
        }],
    )

    # Sonda ping/pong para medir o RTT do transporte micro-ROS -- só faz
    # sentido em hil, já que não há firmware/serial para ecoar em sil.
    comm_jitter_probe_node = Node(
        package='reactive_nav_monitor',
        executable='comm_jitter_probe_node',
        name='comm_jitter_probe_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
        }],
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration('mode'), "' == 'hil'"])),
    )

    rviz_node = GroupAction([
        PushRosNamespace(LaunchConfiguration('robot_namespace')),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', os.path.join(pkg_share, 'rviz', 'reactive_nav_monitor.rviz')],
            parameters=[{'use_sim_time': True}],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
            ],
            additional_env={'LIBGL_ALWAYS_SOFTWARE': '1'},
            condition=IfCondition(LaunchConfiguration('use_rviz')),
        ),
    ])

    shutdown_cleanup = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[
                ExecuteProcess(
                    cmd=['bash', '-c',
                         f'[ -f "{clean_environment_script}" ] && '
                         f'bash "{clean_environment_script}" '
                         f'> /tmp/reactive_nav_clean_on_shutdown.log 2>&1 || true'],
                    shell=False,
                ),
            ],
        ),
    )

    return LaunchDescription([
        usar_rviz_arg,
        robot_namespace_arg,
        world_arg,
        mode_arg,
        episode_id_arg,
        output_dir_arg,
        goal_world_x_arg,
        goal_world_y_arg,
        goal_tolerance_arg,
        episode_monitor_node,
        trajectory_visualizer_node,
        ground_truth_validator_node,
        obstacle_zone_visualizer_node,
        shutdown_cleanup,
        resource_monitor_node,
        rviz_node,
    ])
