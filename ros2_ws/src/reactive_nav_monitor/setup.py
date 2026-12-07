from glob import glob

from setuptools import find_packages, setup

package_name = 'reactive_nav_monitor'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bianca',
    maintainer_email='bi.fernandes@live.com',
    description='Monitoramento e visualizacao do reactive_nav: trajetoria no '
                 'rviz e validacao de meta via verdade absoluta do gazebo. '
                 'Nao participa do controle do robo.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'trajectory_visualizer = reactive_nav_monitor.trajectory_visualizer:main',
            'ground_truth_validator = reactive_nav_monitor.ground_truth_validator:main',
            'obstacle_zone_visualizer = reactive_nav_monitor.obstacle_zone_visualizer:main',
            'episode_monitor_node = reactive_nav_monitor.episode_monitor_node:main',
            'resource_monitor_node = reactive_nav_monitor.resource_monitor_node:main',
            'comm_jitter_probe_node = reactive_nav_monitor.comm_jitter_probe_node:main',
        ],
    },
)
