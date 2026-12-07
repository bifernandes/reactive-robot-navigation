/*
 * File: apf_core.c
 * Author: Bianca Fernandes
 * Copyright (c) 2026 Bianca Fernandes - MIT License
 */

#include "apf_core.h"
#include <math.h>

static Vector2_t vector2_subtract(Vector2_t a, Vector2_t b) {
    Vector2_t r = { a.x - b.x, a.y - b.y };
    return r;
}

static Vector2_t vector2_scale(Vector2_t v, float s) {
    Vector2_t r = { v.x * s, v.y * s };
    return r;
}

static float vector2_magnitude(Vector2_t v) {
    return sqrtf(v.x * v.x + v.y * v.y);
}

float attractive_potential(Vector2_t robot_position,
                            Vector2_t goal_position,
                            const ApfParams_t *params) {
    Vector2_t diff = vector2_subtract(robot_position, goal_position);
    return 0.5f * params->k_att * (diff.x * diff.x + diff.y * diff.y);
}

Vector2_t attractive_force(Vector2_t robot_position,
                       Vector2_t goal_position,
                       const ApfParams_t *params) {
    Vector2_t diff = vector2_subtract(robot_position, goal_position);
    return vector2_scale(diff, -params->k_att);
}

float repulsive_potential(Vector2_t robot_position,
                           Vector2_t obstacle_position,
                           const ApfParams_t *params) {
    Vector2_t diff = vector2_subtract(robot_position, obstacle_position);
    float distance = vector2_magnitude(diff);
    float distance_to_obstacle = (distance > EPSILON) ? distance : EPSILON;
    if (distance_to_obstacle <= params->d0) {
        float term = 1.0f / distance_to_obstacle - 1.0f / params->d0;
        return 0.5f * params->k_rep * term * term;
    }
    return 0.0f;
}

Vector2_t repulsive_force(Vector2_t robot_position,
                      Vector2_t obstacle_position,
                      const ApfParams_t *params) {
    Vector2_t diff = vector2_subtract(robot_position, obstacle_position);
    float distance = vector2_magnitude(diff);
    float distance_to_obstacle = (distance > EPSILON) ? distance : EPSILON;
    if (distance_to_obstacle >= params->d0) {
        Vector2_t zero = { 0.0f, 0.0f };
        return zero;
    }
    Vector2_t unit_vector_from_obstacle = vector2_scale(diff, 1.0f / distance_to_obstacle);
    float magnitude = params->k_rep * (1.0f / distance_to_obstacle - 1.0f / params->d0)
                       * (1.0f / (distance_to_obstacle * distance_to_obstacle));
    return vector2_scale(unit_vector_from_obstacle, magnitude);
}

float total_repulsive_potential(Vector2_t robot_position,
                                 const Vector2_t *obstacle_positions,
                                 size_t n_obstacles,
                                 const ApfParams_t *params) {
    float total = 0.0f;
    for (size_t i = 0; i < n_obstacles; ++i) {
        total += repulsive_potential(robot_position, obstacle_positions[i], params);
    }
    return total;
}

Vector2_t total_repulsive_force(Vector2_t robot_position,
                            const Vector2_t *obstacle_positions,
                            size_t n_obstacles,
                            const ApfParams_t *params) {
    Vector2_t force = { 0.0f, 0.0f };
    for (size_t i = 0; i < n_obstacles; ++i) {
        Vector2_t contribution = repulsive_force(robot_position, obstacle_positions[i], params);
        force.x += contribution.x;
        force.y += contribution.y;
    }
    return force;
}

float resultant_potential(Vector2_t robot_position,
                           Vector2_t goal_position,
                           const Vector2_t *obstacle_positions,
                           size_t n_obstacles,
                           const ApfParams_t *params) {
    return attractive_potential(robot_position, goal_position, params)
         + total_repulsive_potential(robot_position, obstacle_positions, n_obstacles, params);
}

Vector2_t resultant_force(Vector2_t robot_position,
                      Vector2_t goal_position,
                      const Vector2_t *obstacle_positions,
                      size_t n_obstacles,
                      const ApfParams_t *params) {
    Vector2_t attractive = attractive_force(robot_position, goal_position, params);
    Vector2_t repulsive = total_repulsive_force(robot_position, obstacle_positions, n_obstacles, params);
    Vector2_t resultant = { attractive.x + repulsive.x, attractive.y + repulsive.y };
    return resultant;
}
