/*
 * File: apf_controller.c
 * Author: Bianca Fernandes
 * Copyright (c) 2026 Bianca Fernandes - MIT License
 */

#include "apf_controller.h"
#include <math.h>

#define PI 3.14159f

static float normalize_angle(float angle) {
    while (angle > PI) {
        angle -= 2.0f * PI;
    }
    while (angle < -PI) {
        angle += 2.0f * PI;
    }
    return angle;
}

/*
 * Ângulo central do setor do lidar (rad), setor 0 = frente do robô,
 * crescendo anti-horário. Mesma convenção de sensor_packer_node.py.
 */
static float lidar_sector_center_angle_rad(size_t sector) {
    const float fov_rad = 270.0f * PI / 180.0f;
    const float sector_width_rad = fov_rad / (float)LIDAR_SECTOR_COUNT;
    const float angle_min_rad = -fov_rad / 2.0f;
    return angle_min_rad + sector_width_rad * ((float)sector + 0.5f);
}

static float husky_rigid_body_boundary_radius(float angle_rad) {
    float cos_t = fabsf(cosf(angle_rad));
    float sin_t = fabsf(sinf(angle_rad));

    float radius_along_length = (cos_t > EPSILON)
        ? (HUSKY_A200_HALF_LENGTH / cos_t)
        : INFINITY;
    float radius_along_width = (sin_t > EPSILON)
        ? (HUSKY_A200_HALF_WIDTH / sin_t)
        : INFINITY;

    float boundary_radius = fminf(radius_along_length, radius_along_width);
    return boundary_radius + OBSTACLE_SAFETY_MARGIN;
}

void input_control_params_init_defaults(InputControlParams_t *params) {
    if (params == NULL) {
        return;
    }
    params->apf_params.k_att = DEFAULT_KATT;
    params->apf_params.k_rep = DEFAULT_KREP;
    params->apf_params.d0 = DEFAULT_D0;
    params->linear_gain = DEFAULT_LINEAR_GAIN;
    params->angular_gain = DEFAULT_ANGULAR_GAIN;
}

Vector2_t detect_goal_position(const InputSensorData_t *sensor_data) {
    Vector2_t goal_position = { sensor_data->goal_relative_x, sensor_data->goal_relative_y };
    return goal_position;
}

size_t detect_obstacles(const InputSensorData_t *sensor_data,
                         Vector2_t *out_obstacle_positions) {

    size_t obstacle_count = 0;
    for (size_t sector = 0; sector < LIDAR_SECTOR_COUNT; sector++) {
        float raw_range = sensor_data->lidar_sector_ranges[sector];
        if (raw_range > EPSILON) {
            float angle = lidar_sector_center_angle_rad(sector);

            float obstacle_x = LIDAR2D_OFFSET_X + raw_range * cosf(angle);
            float obstacle_y = LIDAR2D_OFFSET_Y + raw_range * sinf(angle);

            float distance_from_center = sqrtf(obstacle_x * obstacle_x + obstacle_y * obstacle_y);
            float direction_from_center = atan2f(obstacle_y, obstacle_x);

            float inflation_radius = husky_rigid_body_boundary_radius(direction_from_center);

            float effective_distance = distance_from_center - inflation_radius;
            if (effective_distance < EPSILON) {
                effective_distance = EPSILON;
            }

            out_obstacle_positions[obstacle_count].x =
                effective_distance * cosf(direction_from_center);
            out_obstacle_positions[obstacle_count].y =
                effective_distance * sinf(direction_from_center);
            obstacle_count++;
        }
    }
    return obstacle_count;
}

OutputCmdVel_t compute_cmd_vel_from_force(Vector2_t force,
                                           const InputControlParams_t *control_params) {

    float force_magnitude = sqrtf(force.x * force.x + force.y * force.y);

    if (force_magnitude <= EPSILON) {
        OutputCmdVel_t cmd_vel = {0.0f, 0.0f};
        return cmd_vel;
    }

    float orientation_error = normalize_angle(atan2f(force.y, force.x));

    float v = control_params->linear_gain * force_magnitude * cosf(orientation_error);
    float w = control_params->angular_gain * orientation_error;

    if (v < 0.0f) {
        v = 0.0f;
    }

    if (v > HUSKY_A200_MAX_LINEAR_VEL)   v = HUSKY_A200_MAX_LINEAR_VEL;
    if (w > HUSKY_A200_MAX_ANGULAR_VEL)  w = HUSKY_A200_MAX_ANGULAR_VEL;
    if (w < -HUSKY_A200_MAX_ANGULAR_VEL) w = -HUSKY_A200_MAX_ANGULAR_VEL;

    OutputCmdVel_t cmd_vel = {v, w};
    return cmd_vel;
}

OutputCmdVel_t apf_control(const InputSensorData_t *sensor_data,
                      const InputControlParams_t *control_params) {

    Vector2_t robot_position = { 0.0f, 0.0f };
    Vector2_t goal_position = detect_goal_position(sensor_data);

    float distance_to_goal = sqrtf(goal_position.x * goal_position.x
                                    + goal_position.y * goal_position.y);
    if (distance_to_goal <= AT_GOAL_THRESHOLD) {
        OutputCmdVel_t cmd_vel = {0.0f, 0.0f};
        return cmd_vel;
    }

    Vector2_t obstacle_positions[LIDAR_SECTOR_COUNT];
    size_t obstacle_count = detect_obstacles(sensor_data, obstacle_positions);

    Vector2_t total_force = resultant_force(robot_position, goal_position,
                                             obstacle_positions, obstacle_count,
                                             &control_params->apf_params);

    return compute_cmd_vel_from_force(total_force, control_params);
}
