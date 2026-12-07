#!/usr/bin/env python3
"""Layout float32[] de reactive_nav/msg/SensorFrame: setores de lidar, depois
goal_relative_x e goal_relative_y (ver sensor_packer_node.py / apf_controller.h)."""

LIDAR_SECTOR_COUNT = 30
GOAL_RELATIVE_X_INDEX = LIDAR_SECTOR_COUNT + 0
GOAL_RELATIVE_Y_INDEX = LIDAR_SECTOR_COUNT + 1
SENSOR_FRAME_EXPECTED_SIZE = LIDAR_SECTOR_COUNT + 2
