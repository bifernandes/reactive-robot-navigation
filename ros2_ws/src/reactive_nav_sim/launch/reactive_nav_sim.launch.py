#!/usr/bin/env python3
import math
import os

import yaml
from ament_index_python.packages import (get_package_prefix,
                                          get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument,
                             ExecuteProcess, GroupAction, IncludeLaunchDescription,
                             OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                             TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace

VALID_MODES = ['sil', 'hil']


def list_available_worlds(pkg_reactive_nav_sim):
    worlds_dir = os.path.join(pkg_reactive_nav_sim, 'worlds')
    return sorted(
        os.path.splitext(name)[0]
        for name in os.listdir(worlds_dir)
        if name.endswith('.sdf'))


def build_launch(context, *args, **kwargs):
    pkg_reactive_nav_sim = get_package_share_directory('reactive_nav_sim')
    pkg_reactive_nav = get_package_share_directory('reactive_nav')
    pkg_reactive_nav_monitor = get_package_share_directory('reactive_nav_monitor')
    pkg_clearpath_gz = get_package_share_directory('clearpath_gz')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    episode_output_dir = LaunchConfiguration('episode_output_dir')

    world_name = LaunchConfiguration('world').perform(context)
    available_worlds = list_available_worlds(pkg_reactive_nav_sim)
    if world_name not in available_worlds:
        raise ValueError(
            f"mundo '{world_name}' invalido, use um de {available_worlds}")
    world_file_without_extension = os.path.join(
        pkg_reactive_nav_sim, 'worlds', world_name)
    world_file = world_file_without_extension + '.sdf'
    with open(world_file) as f:
        has_moving_obstacle = 'gz-sim-trajectory-follower-system' in f.read()
    spawn_x = LaunchConfiguration('spawn_x').perform(context)
    spawn_y = LaunchConfiguration('spawn_y').perform(context)
    spawn_yaw = LaunchConfiguration('spawn_yaw').perform(context)
    spawn_x_f = float(spawn_x)
    spawn_y_f = float(spawn_y)
    spawn_yaw_f = float(spawn_yaw)
    off_x = float(LaunchConfiguration('goal_x').perform(context))
    off_y = float(LaunchConfiguration('goal_y').perform(context))
    cos_yaw, sin_yaw = math.cos(spawn_yaw_f), math.sin(spawn_yaw_f)
    goal_x_world = spawn_x_f + cos_yaw * off_x - sin_yaw * off_y
    goal_y_world = spawn_y_f + sin_yaw * off_x + cos_yaw * off_y

    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless')
    setup_path = LaunchConfiguration('setup_path')
    robot_namespace = LaunchConfiguration('robot_namespace')
    robot_namespace_str = robot_namespace.perform(context)
    mode = LaunchConfiguration('mode')
    cmd_vel_topic = ['/', robot_namespace, '/cmd_vel']

    gz_sim_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            os.path.join(pkg_clearpath_gz, 'worlds') + ':',
            os.path.join(pkg_clearpath_gz, 'meshes') + ':',
            ':' + ':'.join(os.path.join(p, 'share')
                            for p in os.getenv('AMENT_PREFIX_PATH', '').split(':')),
        ],
    )

    clock_bridge_headless = Node(
        name='clock_bridge',
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        condition=IfCondition(headless),
    )

    gz_sim_com_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(pkg_clearpath_gz, 'launch', 'gz_sim.launch.py')]),
        condition=UnlessCondition(headless),
        launch_arguments=[('world', world_file_without_extension)],
    )

    gz_sim_sem_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')]),
        condition=IfCondition(headless),
        launch_arguments=[('gz_args', [world_file, ' -r -s -v 4'])],
    )

    spawn_husky = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(pkg_reactive_nav_sim, 'launch', 'robot_spawn_lidar_capped.launch.py')]),
        launch_arguments=[
            ('use_sim_time', use_sim_time),
            ('setup_path', setup_path),
            ('world', world_file_without_extension),
            ('x', spawn_x),
            ('y', spawn_y),
            ('z', '0.15'),
            ('yaw', spawn_yaw),
        ],
    )

    ground_truth_robot_bridge = Node(
        name='ground_truth_pose_bridge',
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_reactive_nav_sim, 'config', 'ground_truth_bridge.yaml'),
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    ground_truth_obstacles_bridge = Node(
        name='obstacle_ground_truth_bridge',
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_reactive_nav_sim, 'config', 'obstacle_ground_truth_bridge.yaml'),
            'use_sim_time': use_sim_time,
        }],
        output='screen',
        condition=IfCondition(str(has_moving_obstacle)),
    )

    # Substitui a cadeia world->odom + odom->base_link (ekf_node, desativado em
    # husky_a200/robot.yaml); publica world->base_link direto do ground truth,
    # único publicador de pose na tf tree.
    ground_truth_tf_broadcaster = Node(
        name='ground_truth_tf_broadcaster',
        package='reactive_nav_sim',
        executable='ground_truth_tf_broadcaster.py',
        namespace=robot_namespace,
        remappings=[('/tf', 'tf')],
        parameters=[{
            'ground_truth_frame': f'{robot_namespace_str}/robot',
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    goal_input_node = Node(
        name='goal_input_node',
        package='reactive_nav_sim',
        executable='goal_input_node.py',
        parameters=[{
            'goal_x_world': goal_x_world,
            'goal_y_world': goal_y_world,
            'goal_clicked_topic': '/goal_pose_clicked',
            'expected_frame_id': 'world',
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    reactive_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [pkg_reactive_nav, '/launch/reactive_nav.launch.py']),
        launch_arguments=[
            ('use_sim_time', use_sim_time),
            ('mode', mode),
            ('k_att', LaunchConfiguration('k_att')),
            ('k_rep', LaunchConfiguration('k_rep')),
            ('d0', LaunchConfiguration('d0')),
            ('linear_gain', LaunchConfiguration('linear_gain')),
            ('angular_gain', LaunchConfiguration('angular_gain')),
            ('cmd_vel_topic', cmd_vel_topic),
        ],
    )

    ground_truth_validator = Node(
        package='reactive_nav_monitor',
        executable='ground_truth_validator',
        name='ground_truth_validator_node',
        output='screen',
        parameters=[{
            'goal_world_x': goal_x_world,
            'goal_world_y': goal_y_world,
            'use_sim_time': use_sim_time,
        }],
    )

    # Validação silenciosa do episódio (CSV, sem saída no terminal), só ativa
    # com enable_monitor:=true; `mode` vira só metadado no CSV.
    episode_monitor = Node(
        package='reactive_nav_monitor',
        executable='episode_monitor_node',
        name='episode_monitor_node',
        output='log',
        parameters=[{
            'goal_world_x': goal_x_world,
            'goal_world_y': goal_y_world,
            'cmd_vel_topic': cmd_vel_topic,
            'mode': mode,
            'world': world_name,
            'use_sim_time': use_sim_time,
            'output_dir': episode_output_dir,
            # Vinculado ao mesmo d0 do controlador (reactive_nav), para
            # obstacle_reaction_range_m nunca divergir quando d0 é sobrescrito na linha de comando.
            'obstacle_reaction_range_m': LaunchConfiguration('d0'),
        }],
        condition=IfCondition(LaunchConfiguration('enable_monitor')),
    )

    # Publica [cpu_percent, memory_rss_mb] em /reactive_nav/resource_usage via psutil;
    # só produz dados no modo SIL (no HIL o firmware não publica telemetria própria).
    resource_monitor = Node(
        package='reactive_nav_monitor',
        executable='resource_monitor_node',
        name='resource_monitor_node',
        output='log',
        parameters=[{
            'use_sim_time': use_sim_time,
        }],
        condition=IfCondition(LaunchConfiguration('enable_monitor')),
    )

    # Sonda ping/pong para medir o RTT do transporte micro-ROS, só faz sentido em hil;
    # usa os tópicos padrão (ping/pong/comm_rtt_ms) já compatíveis com communication_task.c.
    comm_jitter_probe = Node(
        package='reactive_nav_monitor',
        executable='comm_jitter_probe_node',
        name='comm_jitter_probe_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
        }],
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'hil' and '",
            LaunchConfiguration('enable_monitor'), "' == 'true'",
        ])),
    )

    trajectory_visualizer = Node(
        package='reactive_nav_monitor',
        executable='trajectory_visualizer',
        name='trajectory_visualizer',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    obstacle_zone_visualizer = Node(
        package='reactive_nav_monitor',
        executable='obstacle_zone_visualizer',
        name='obstacle_zone_visualizer',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'world': world_name,
        }],
    )

    rviz = GroupAction([
        PushRosNamespace(robot_namespace),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', pkg_reactive_nav_monitor + '/rviz/reactive_nav_monitor.rviz'],
            parameters=[{'use_sim_time': use_sim_time}],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
            ],
            additional_env={'LIBGL_ALWAYS_SOFTWARE': '1'},
            condition=IfCondition(LaunchConfiguration('start_rviz')),
        ),
    ])

    delayed_pipeline = TimerAction(
        period=LaunchConfiguration('pipeline_start_delay'),
        actions=[reactive_nav, ground_truth_validator, resource_monitor,
                 comm_jitter_probe],
    )
    delayed_visualization = TimerAction(
        period=LaunchConfiguration('viz_start_delay'),
        actions=[trajectory_visualizer, obstacle_zone_visualizer, rviz],
    )

    return [
        gz_sim_resource_path, clock_bridge_headless,
        gz_sim_com_gui, gz_sim_sem_gui,
        spawn_husky,
        ground_truth_robot_bridge, ground_truth_obstacles_bridge,
        ground_truth_tf_broadcaster,
        goal_input_node,
        # Sobe junto com o início/spawn do mundo (sem TimerAction), para
        # time_to_spawn/time_to_controller_start serem medidos do zero do episódio.
        episode_monitor,
        delayed_pipeline,
        delayed_visualization,
    ]


def discover_workspace_root(pkg_share_dir):
    """A partir de .../ros2_ws/install/<pkg>/share/<pkg>, sobe 4 níveis até a
    raiz do workspace, sem depender de caminho absoluto fixo."""
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
        pkg_share_dir))))


def generate_launch_description():
    pkg_reactive_nav_sim = get_package_share_directory('reactive_nav_sim')
    pkg_reactive_nav_monitor = get_package_share_directory('reactive_nav_monitor')
    default_setup_path = os.path.join(pkg_reactive_nav_sim, 'config', 'husky_a200')
    available_worlds = list_available_worlds(pkg_reactive_nav_sim)

    workspace_root = discover_workspace_root(pkg_reactive_nav_monitor)
    default_episode_output_dir = os.path.join(workspace_root, 'reactive_nav_episodes')

    # Garante que um Ctrl+C (ou qualquer shutdown do launch) sempre acione
    # clean_environment.sh, matando processos de gazebo/rviz/bridge que o SIGINT não finaliza.
    clean_environment_script = os.path.join(workspace_root, 'clean_environment.sh')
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

    config_simulation_path = os.path.join(
        pkg_reactive_nav_sim, 'config', 'config_simulation.yaml')
    with open(config_simulation_path) as f:
        config_simulation = yaml.safe_load(f)

    robot_spawn_x = float(config_simulation['robot_spawn_x'])
    robot_spawn_y = float(config_simulation['robot_spawn_y'])
    robot_spawn_yaw = float(config_simulation['robot_spawn_yaw'])
    goal_global_x = float(config_simulation['goal_global_x'])
    goal_global_y = float(config_simulation['goal_global_y'])

    cos_yaw = math.cos(robot_spawn_yaw)
    sin_yaw = math.sin(robot_spawn_yaw)
    dx = goal_global_x - robot_spawn_x
    dy = goal_global_y - robot_spawn_y
    goal_x_default = cos_yaw * dx + sin_yaw * dy
    goal_y_default = -sin_yaw * dx + cos_yaw * dy

    default_world = available_worlds[0] if available_worlds else ''

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value=default_world,
            choices=available_worlds),
        DeclareLaunchArgument(
            'mode', default_value='sil', choices=VALID_MODES),
        DeclareLaunchArgument(
            'headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'start_rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'enable_monitor', default_value='false', choices=['true', 'false'],
            description='true to bring up episode_monitor_node '
                         '(reactive_nav_monitor): validates the episode and '
                         'writes a CSV (spawn time, controller start time, '
                         'sensor_frame/cmd_vel frequency, performance and '
                         'SUCCESS/FAILURE verdict) -- prints nothing to the '
                         'terminal.'),
        DeclareLaunchArgument(
            'episode_output_dir', default_value=default_episode_output_dir,
            description='Folder where episode_monitor_node writes the CSVs '
                         '(episode_<id>_timeseries.csv and '
                         'episodes_summary.csv). Default: '
                         'reactive_nav_episodes/ at the ros2_ws workspace '
                         'root, to stay with the project instead of '
                         'scattered in the user home.'),
        DeclareLaunchArgument(
            'setup_path', default_value=default_setup_path),
        DeclareLaunchArgument(
            'robot_namespace', default_value='a200_0000'),
        DeclareLaunchArgument(
            'goal_x', default_value=str(goal_x_default)),
        DeclareLaunchArgument(
            'goal_y', default_value=str(goal_y_default)),
        DeclareLaunchArgument(
            'spawn_x', default_value=str(robot_spawn_x)),
        DeclareLaunchArgument(
            'spawn_y', default_value=str(robot_spawn_y)),
        DeclareLaunchArgument(
            'spawn_yaw', default_value=str(robot_spawn_yaw)),
        DeclareLaunchArgument(
            'pipeline_start_delay', default_value='15.0'),
        DeclareLaunchArgument(
            'viz_start_delay', default_value='10.0'),
        DeclareLaunchArgument(
            'k_att', default_value=str(float(config_simulation['k_att']))),
        shutdown_cleanup,
        DeclareLaunchArgument(
            'k_rep', default_value=str(float(config_simulation['k_rep']))),
        DeclareLaunchArgument(
            'd0', default_value=str(float(config_simulation['d0']))),
        DeclareLaunchArgument(
            'linear_gain', default_value=str(float(config_simulation['linear_gain']))),
        DeclareLaunchArgument(
            'angular_gain', default_value=str(float(config_simulation['angular_gain']))),
        OpaqueFunction(function=build_launch),
    ])
