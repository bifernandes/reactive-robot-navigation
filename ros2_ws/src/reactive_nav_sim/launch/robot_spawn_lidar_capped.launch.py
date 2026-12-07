"""Igual a clearpath_gz/robot_spawn.launch.py, mas corrige o max_range do
sick_lms1xx de 25.0 para 5.0 após a geração do xacro, para bater com sensor_packer_node.py.
"""
import os

from clearpath_config.clearpath_config import ClearpathConfig

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Precisa bater com reactive_nav_params.yaml: sensor_packer_node.lidar_max_range
LIDAR_MAX_RANGE_GAZEBO = '5.0'

ARGUMENTS = [
    DeclareLaunchArgument('rviz', default_value='false',
                          choices=['true', 'false'],
                          description='Start rviz.'),
    DeclareLaunchArgument('use_sim_time', default_value='true',
                          choices=['true', 'false'],
                          description='use_sim_time'),
    DeclareLaunchArgument('world', default_value='warehouse',
                          description='Gazebo World'),
    DeclareLaunchArgument('setup_path',
                          default_value=[EnvironmentVariable('HOME'), '/clearpath/'],
                          description='Clearpath setup path'),
    DeclareLaunchArgument('generate',
                          default_value='true',
                          choices=['true', 'false'],
                          description='Generate parameters and launch files'),
]

for pose_element in ['x', 'y', 'yaw']:
    ARGUMENTS.append(DeclareLaunchArgument(pose_element, default_value='0.0',
                     description=f'{pose_element} component of the robot pose.'))

ARGUMENTS.append(DeclareLaunchArgument('z', default_value='0.15',
                 description='z component of the robot pose.'))


def launch_setup(context, *args, **kwargs):
    setup_path = LaunchConfiguration('setup_path').perform(context)
    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')
    generate = LaunchConfiguration('generate')

    clearpath_config = ClearpathConfig(os.path.join(setup_path, 'robot.yaml'))
    namespace = clearpath_config.system.namespace
    if namespace in ('', '/'):
        robot_name = 'robot'
    else:
        robot_name = namespace + '/robot'

    pkg_clearpath_viz = FindPackageShare('clearpath_viz')

    rviz_launch = PathJoinSubstitution(
        [pkg_clearpath_viz, 'launch', 'view_robot.launch.py'])

    launch_file_platform_service = PathJoinSubstitution(
        [setup_path, 'platform', 'launch', 'platform-service.launch.py'])

    launch_file_sensors_service = PathJoinSubstitution(
        [setup_path, 'sensors', 'launch', 'sensors-service.launch.py'])

    group_action_spawn_robot = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file_platform_service),
            launch_arguments=[
                ('prefix', ['/world/', world, '/model/', robot_name, '/link/base_link/sensor/'])
            ]
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file_sensors_service),
            launch_arguments=[
                ('prefix', ['/world/', world, '/model/', robot_name, '/link/base_link/sensor/'])
            ]
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            namespace=namespace,
            arguments=[
                '-name', robot_name,
                '-x', x,
                '-y', y,
                '-z', z,
                '-Y', yaw,
                '-topic', 'robot_description'],
            output='screen'
        )
    ])

    node_generate_description = Node(
        package='clearpath_generator_common',
        executable='generate_description',
        condition=IfCondition(generate),
        arguments=['-s', setup_path],
    )

    node_generate_semantic_description = Node(
        package='clearpath_generator_common',
        executable='generate_semantic_description',
        condition=IfCondition(generate),
        arguments=['-s', setup_path],
    )

    node_generate_launch = Node(
        package='clearpath_generator_gz',
        executable='generate_launch',
        condition=IfCondition(generate),
        arguments=['-s', setup_path],
    )

    node_generate_param = Node(
        package='clearpath_generator_gz',
        executable='generate_param',
        condition=IfCondition(generate),
        arguments=['-s', setup_path],
    )

    # Ver o docstring do módulo: corrige o max_range do lidar antes que algo
    # leia o xacro gerado.
    node_patch_lidar_max_range = ExecuteProcess(
        cmd=[
            'sed', '-i',
            's/max_range="25.0"/max_range="' + LIDAR_MAX_RANGE_GAZEBO + '"/',
            PathJoinSubstitution([setup_path, 'robot.urdf.xacro']),
        ],
        name='patch_lidar_max_range',
        output='screen',
        condition=IfCondition(generate),
    )

    event_generate_description = RegisterEventHandler(
        OnProcessExit(
            target_action=node_generate_description,
            on_exit=[node_patch_lidar_max_range],
        )
    )

    event_patch_lidar_max_range = RegisterEventHandler(
        OnProcessExit(
            target_action=node_patch_lidar_max_range,
            on_exit=[node_generate_semantic_description],
        )
    )

    event_generate_semantic_description = RegisterEventHandler(
        OnProcessExit(
            target_action=node_generate_semantic_description,
            on_exit=[node_generate_launch],
        )
    )

    event_generate_launch = RegisterEventHandler(
        OnProcessExit(
            target_action=node_generate_launch,
            on_exit=[node_generate_param],
        )
    )

    event_generate_param = RegisterEventHandler(
        OnProcessExit(
            target_action=node_generate_param,
            on_exit=[group_action_spawn_robot],
        )
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([rviz_launch]),
        launch_arguments=[
            ('namespace', namespace),
            ('use_sim_time', use_sim_time)
        ],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    do_generate = GroupAction(
        actions=[
            node_generate_description,
            event_generate_description,
            event_patch_lidar_max_range,
            event_generate_semantic_description,
            event_generate_launch,
            event_generate_param,
            rviz,
        ],
        condition=IfCondition(LaunchConfiguration('generate'))
    )

    do_not_generate = GroupAction(
        actions=[group_action_spawn_robot],
        condition=UnlessCondition(LaunchConfiguration('generate'))
    )

    return [do_generate, do_not_generate]


def generate_launch_description():
    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
