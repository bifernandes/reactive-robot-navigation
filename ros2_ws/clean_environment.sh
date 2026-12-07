#!/usr/bin/env bash

# Usar:
#   bash clean_environment.sh

# Em seguida, certifique-se de que a verificação final não exiba nada além do processo 
# de descoberta do ROS 2 (daemon) antes de iniciar novamente.

set -u

echo "Stopping all reactive_nav_sim / reactive_nav_monitor processes"

for pattern in \
    "ros2 launch reactive_nav_sim" \
    "ros2 launch reactive_nav_monitor" \
    "ros2 launch reactive_nav " \
    "gz sim" \
    "gzserver" \
    "gzclient" \
    "parameter_bridge" \
    "static_transform_publisher" \
    "robot_state_publisher" \
    "controller_manager" \
    "ekf_node" \
    "twist_mux" \
    "twist_server_node" \
    "joy_node" \
    "joy_linux_node" \
    "teleop_twist_joy" \
    "interactive_marker_twist_server" \
    "marker_server" \
    "teleop_node" \
    "topic_tools" \
    "stm32_cmd_vel_watchdog" \
    "stm32_cmd_vel_relay" \
    "rviz2" \
    "trajectory_visualizer" \
    "obstacle_zone_visualizer" \
    "ground_truth_validator" \
    "ground_truth_tf_broadcaster" \
    "episode_monitor_node" \
    "resource_monitor_node" \
    "comm_jitter_probe_node" \
    "micro_ros_agent" \
    "controller_node" \
    "goal_input_node" \
    "sensor_packer_node" \
    ; do
    pkill -9 -f "$pattern" 2>/dev/null
done

sleep 2

# O pkill -9 acima mata os processos no SO, mas nao da' tempo do
# participante DDS de cada no' avisar a saida de forma limpa -- o
# ros2-daemon (quem responde ao "ros2 node list") mantem em cache essas
# entradas ate' o timeout de liveliness do DDS expirar sozinho, entao por
# um tempo "ros2 node list" ainda mostra nos que ja morreram de verdade
# (confirmavel com ps aux, que nao os lista mais). Reiniciar o daemon
# aqui forca ele a reconstruir o grafo do zero na proxima consulta, em
# vez de esperar esse timeout.
echo ""
echo "Restarting ros2 daemon to drop stale/ghost node entries"
ros2 daemon stop >/dev/null 2>&1 || true
sleep 1
ros2 daemon start >/dev/null 2>&1 || true

echo ""
echo "=== Remaining matching processes (should be empty except for ros2-daemon) ==="
ps aux | grep -E 'ros2|gz sim|gzserver|gzclient|rviz|robot_state_publisher|controller_manager|ekf_node|twist_mux|twist_server_node|joy_node|relay|static_transform|parameter_bridge|micro_ros_agent|controller_node|sensor_packer_node|goal_input_node|ground_truth_validator|ground_truth_tf_broadcaster|episode_monitor_node|resource_monitor_node|comm_jitter_probe_node|trajectory_visualizer|obstacle_zone_visualizer|stm32_cmd_vel' \
    | grep -v grep \
    | grep -v 'ros2-daemon' \
    | grep -v 'clean_environment.sh'

echo ""
echo "If the list above is empty, the environment is clean."
echo "If anything is still listed, run this script again before starting."
