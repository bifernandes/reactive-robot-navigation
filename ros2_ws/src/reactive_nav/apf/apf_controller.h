/*
 * File: apf_controller.h
 * Author: Bianca Fernandes
 * Copyright (c) 2026 Bianca Fernandes - MIT License
 */

#ifndef APF_CONTROLLER_H
#define APF_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "apf_core.h"

/* Número máximo de setores do projeto, divididos em fatias iguais do
 * FOV real de 270° do lidar SICK LMS1xx (ver sensor_packer_node.py). */
#define LIDAR_SECTOR_COUNT 30

/* Total de features do payload reactive_nav/sensor_frame: LIDAR_SECTOR_COUNT
 * setores + vetor do goal (dx, dy); fonte única de verdade do layout. */
#define REACTIVE_NAV_NUM_FEATURES (LIDAR_SECTOR_COUNT + 2U)

#define DEFAULT_KATT          1.5f
#define DEFAULT_KREP          1.0f
/* d0 = 1.5 m, validado empiricamente (SIL+HIL, 32 episódios): resposta
 * angular só é notável (|w| > 0.03 rad/s) a ~2.38 m (desvio 0.19 m) do obstáculo. */
#define DEFAULT_D0            1.5f
#define DEFAULT_LINEAR_GAIN   0.5f
#define DEFAULT_ANGULAR_GAIN  0.25f

#define HUSKY_A200_MAX_LINEAR_VEL    1.0f
#define HUSKY_A200_MAX_ANGULAR_VEL   1.0f

#define HUSKY_A200_LENGTH   0.99f
#define HUSKY_A200_WIDTH    0.67f
#define HUSKY_A200_HEIGHT   0.39f

#define HUSKY_A200_HALF_LENGTH (HUSKY_A200_LENGTH / 2.0f)
#define HUSKY_A200_HALF_WIDTH  (HUSKY_A200_WIDTH / 2.0f)
#define OBSTACLE_SAFETY_MARGIN 0.15f

#define AT_GOAL_THRESHOLD 0.5f

#define LIDAR2D_OFFSET_X 0.2206f
#define LIDAR2D_OFFSET_Y 0.0f

typedef struct {
    ApfParams_t apf_params;
    float linear_gain;
    float angular_gain;
} InputControlParams_t;

void input_control_params_init_defaults(InputControlParams_t *params);

/*
 * Espelha, campo a campo, o vetor float32[] recebido via UART (ver
 * application.h, REACTIVE_NAV_NUM_FEATURES): setores do lidar + goal (dx, dy).
 */
typedef struct {
    float lidar_sector_ranges[LIDAR_SECTOR_COUNT];
    float goal_relative_x;
    float goal_relative_y;
} InputSensorData_t;

typedef struct {
    float vel_linear;
    float vel_angular;
} OutputCmdVel_t;

/* Posição do goal relativa ao robô. */
Vector2_t detect_goal_position(const InputSensorData_t *sensor_data);

/*
 * Converte setores do lidar em posições de obstáculos relativas ao robô,
 * já no espaço de configuração (C-space) do Husky A200.
 */
size_t detect_obstacles(const InputSensorData_t *sensor_data,
                         Vector2_t *out_obstacle_positions);

/*
 * Pipeline completo: detecta goal/obstáculos, calcula a força resultante
 * e converte em (v, w); retorna (0,0) dentro de AT_GOAL_THRESHOLD.
 */
OutputCmdVel_t apf_control(const InputSensorData_t *sensor_data,
                      const InputControlParams_t *control_params);

/*
 * Lei de controle proporcional (P): converte a força resultante em (v, w)
 * para cinemática diferencial ideal. Ver apf_controller.c para a derivação.
 */
OutputCmdVel_t compute_cmd_vel_from_force(Vector2_t force,
                                           const InputControlParams_t *control_params);

#ifdef __cplusplus
}
#endif

#endif /* APF_CONTROLLER_H */
