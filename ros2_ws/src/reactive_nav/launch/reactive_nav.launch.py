#!/usr/bin/env python3
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

VALID_MODES = ['sil', 'hil']


def generate_launch_description():
    pkg_reactive_nav = get_package_share_directory('reactive_nav')
    # Garante que um Ctrl+C (ou qualquer shutdown do launch) acione
    # clean_environment.sh, matando processos que o SIGINT não finaliza.
    workspace_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(pkg_reactive_nav))))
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
    reactive_nav_config_path = os.path.join(
        pkg_reactive_nav, 'config', 'reactive_nav_params.yaml')
    with open(reactive_nav_config_path) as f:
        reactive_nav_config = yaml.safe_load(f)
    microcontroller_config = reactive_nav_config['microcontroller']['ros__parameters']
    serial_device_default = str(microcontroller_config['serial_device'])
    baudrate_default = str(microcontroller_config['baudrate'])

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution(
            [FindPackageShare('reactive_nav'), 'config', 'reactive_nav_params.yaml']),
        description='Arquivo yaml com os parametros do pipeline reactive_nav.')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Usa o relogio do gazebo (sim) se true.')

    mode_arg = DeclareLaunchArgument(
        'mode', default_value='sil', choices=VALID_MODES,
        description='sil: controller_node roda aqui e publica '
                     'cmd_vel diretamente. hil: a placa stm32f411ceu6 '
                     'calcula o cmd_vel sozinha via micro-ros -- este '
                     'launch sobe o micro_ros_agent (bridge serial) e o '
                     'stm32_cmd_vel_watchdog (repassa /stm32/cmd_vel '
                     'para cmd_vel_topic com seguranca de watchdog).')

    serial_device_arg = DeclareLaunchArgument(
        'serial_device', default_value=serial_device_default,
        description='(mode:=hil apenas) porta serial onde a placa '
                     'stm32f411ceu6 aparece (st-link virtual com port) '
                     '-- default vem de serial_device em '
                     'config/reactive_nav_params.yaml.')

    baudrate_arg = DeclareLaunchArgument(
        'baudrate', default_value=baudrate_default,
        description='(mode:=hil apenas) tem que bater com o baudrate '
                     'configurado na uart do firmware -- default vem '
                     'de baudrate em config/reactive_nav_params.yaml.')

    cmd_vel_topic_arg = DeclareLaunchArgument(
        'cmd_vel_topic', default_value='/a200_0000/cmd_vel',
        description='topico final de cmd_vel do robo: em sil e onde o '
                     'controller_node publica o TwistStamped calculado; '
                     'em hil e onde o stm32_cmd_vel_watchdog repassa o '
                     '/stm32/cmd_vel recebido da placa.')

    k_att_arg = DeclareLaunchArgument('k_att', default_value='')
    k_rep_arg = DeclareLaunchArgument('k_rep', default_value='')
    d0_arg = DeclareLaunchArgument('d0', default_value='')
    linear_gain_arg = DeclareLaunchArgument('linear_gain', default_value='')
    angular_gain_arg = DeclareLaunchArgument('angular_gain', default_value='')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    mode = LaunchConfiguration('mode')
    is_hil = IfCondition(PythonExpression(["'", mode, "' == 'hil'"]))
    with_controller = PythonExpression(["'true' if '", mode, "' == 'sil' else 'false'"])

    sensor_packer_node = Node(
        package='reactive_nav',
        executable='sensor_packer_node',
        name='sensor_packer_node',
        output='screen',
        parameters=[params_file, {
            'use_sim_time': use_sim_time,
            'mode': mode,
        }])

    controller_node = Node(
        package='reactive_nav',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[params_file, {
            'use_sim_time': use_sim_time,
            'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
            'k_att': PythonExpression(
                ["float('", LaunchConfiguration('k_att'), "') if '",
                 LaunchConfiguration('k_att'), "' else 1.5"]),
            'k_rep': PythonExpression(
                ["float('", LaunchConfiguration('k_rep'), "') if '",
                 LaunchConfiguration('k_rep'), "' else 1.0"]),
            'd0': PythonExpression(
                ["float('", LaunchConfiguration('d0'), "') if '",
                 LaunchConfiguration('d0'), "' else 1.5"]),
            'linear_gain': PythonExpression(
                ["float('", LaunchConfiguration('linear_gain'), "') if '",
                 LaunchConfiguration('linear_gain'), "' else 0.5"]),
            'angular_gain': PythonExpression(
                ["float('", LaunchConfiguration('angular_gain'), "') if '",
                 LaunchConfiguration('angular_gain'), "' else 0.25"]),
        }],
        condition=IfCondition(with_controller))

    micro_ros_agent = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        output='screen',
        arguments=['serial', '--dev', LaunchConfiguration('serial_device'),
                   '-b', LaunchConfiguration('baudrate')],
        condition=is_hil,
    )

    cmd_vel_watchdog = Node(
        package='reactive_nav',
        executable='stm32_cmd_vel_watchdog',
        name='stm32_cmd_vel_watchdog',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/stm32/cmd_vel',
            'output_topic': LaunchConfiguration('cmd_vel_topic'),
        }],
        condition=is_hil,
    )

    hil_gains_warning = LogInfo(
        msg=['[reactive_nav] hil mode: k_att=', LaunchConfiguration('k_att'),
             ' k_rep=', LaunchConfiguration('k_rep'), ' d0=', LaunchConfiguration('d0'),
             ' linear_gain=', LaunchConfiguration('linear_gain'),
             ' angular_gain=', LaunchConfiguration('angular_gain'),
             ' are NOT sent to the stm32 board (it has no parameter server)'
             ' edit and reflash the board if you need to change these values for real.'],
        condition=is_hil,
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        mode_arg,
        serial_device_arg,
        baudrate_arg,
        cmd_vel_topic_arg,
        k_att_arg,
        k_rep_arg,
        d0_arg,
        linear_gain_arg,
        angular_gain_arg,
        sensor_packer_node,
        controller_node,
        shutdown_cleanup,
        micro_ros_agent,
        cmd_vel_watchdog,
        hil_gains_warning,
    ])
