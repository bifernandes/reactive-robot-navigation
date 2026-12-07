/*
 * File: apf_core.h
 * Author: Bianca Fernandes
 * Copyright (c) 2026 Bianca Fernandes - MIT License
 *
 * Descrição:
 * Implementa apenas as formulações matemáticas do método Artificial
 * Potential Field (APF) de Khatib (1985) para desvio de obstáculos.
 *
 * Nota: Não é um controlador. Para isso, é necessário a camada que converte
 * forças em comandos de movimento.
 *
 * Reference:
 * O. Khatib, "Real-time obstacle avoidance for manipulators and mobile
 * robots," Proceedings. 1985 IEEE International Conference on Robotics
 * and Automation, St. Louis, MO, USA, 1985, pp. 500-505,
 * doi: 10.1109/ROBOT.1985.1087247.
 *
 * Implementation references:
 * SHARMA, S. artificial-potential-field-path-planning. GitHub, 2024.
 * Available at:
 * https://github.com/snktshrma/artificial-potential-field-path-planning/tree/main.
 * Safety fork maintained by the author at:
 * https://github.com/snktshrma/artificial-potential-field-path-planning/tree/main.
 * Accessed: Oct 10, 2026. MIT License.
 *
 * SZCZEPANSKI, Rafal. Artificial Potential Field path planning algorithm.
 * MATLAB Central File Exchange, 2023. Available at:
 * https://www.mathworks.com/matlabcentral/fileexchange/126455-artificial-potential-field-path-planning-algorithm/files/APF_example.m
 * Accessed: Oct 17, 2026.
 */


#ifndef APF_CORE_H
#define APF_CORE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>

#define EPSILON 1e-6f /* evita divisão por zero */

typedef struct {
    float x;
    float y;
} Vector2_t;

typedef struct {
    float k_att;
    float k_rep;
    float d0;
} ApfParams_t;

/*
 * Potencial atrativo entre robô e objetivo (Eq. 11): U_xd(x) = 1/2 * k * (x - x_d)^2
 */
float attractive_potential(Vector2_t robot_position,
                            Vector2_t goal_position,
                            const ApfParams_t *params);

/*
 * Força atrativa até o objetivo (Eq. 10): F*_x_d = -k * (x - x_d), com F*_x_d = -grad[U_x_d(x)]
 */
Vector2_t attractive_force(Vector2_t robot_position,
                       Vector2_t goal_position,
                       const ApfParams_t *params);

/*
 * Potencial repulsivo dentro do limite de influência rho_0 (Eq. 17): U_O(x) = 1/2 * eta * (1/rho - 1/rho_0)^2, for rho <= rho_0, and U_O(x) = 0, for rho > rho_0
 */
float repulsive_potential(Vector2_t robot_position,
                           Vector2_t obstacle_position,
                           const ApfParams_t *params);

/*
 * Força repulsiva (Eq. 18): F*(O,psp) = eta * (1/rho - 1/rho_0) * 1/rho^2 * D(rho)/Dx, for rho <= rho_0, and F*(O,psp) = 0 for rho > rho_0
 */
Vector2_t repulsive_force(Vector2_t robot_position,
                      Vector2_t obstacle_position,
                      const ApfParams_t *params);

/*
 * Soma do potencial repulsivo (Eq. 17) de todos os obstáculos, isolada do termo atrativo.
 */
float total_repulsive_potential(Vector2_t robot_position,
                                 const Vector2_t *obstacle_positions,
                                 size_t n_obstacles,
                                 const ApfParams_t *params);

/*
 * Soma da força repulsiva (Eq. 18) de todos os obstáculos.
 */
Vector2_t total_repulsive_force(Vector2_t robot_position,
                            const Vector2_t *obstacle_positions,
                            size_t n_obstacles,
                            const ApfParams_t *params);

/*
 * Potencial resultante (Eq. 7): U_art(x) = U_x_d(x) + U_O(x)
 */
float resultant_potential(Vector2_t robot_position,
                           Vector2_t goal_position,
                           const Vector2_t *obstacle_positions,
                           size_t n_obstacles,
                           const ApfParams_t *params);

/*
 * Força resultante (Eq. 9): F* = F*_x_d + F*_O
 */
Vector2_t resultant_force(Vector2_t robot_position,
                      Vector2_t goal_position,
                      const Vector2_t *obstacle_positions,
                      size_t n_obstacles,
                      const ApfParams_t *params);

#ifdef __cplusplus
}
#endif

#endif /* APF_CORE_H */
