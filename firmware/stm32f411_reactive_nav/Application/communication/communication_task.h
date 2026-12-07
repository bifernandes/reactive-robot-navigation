/*
 * File: communication_task.h
 *
 * Task responsável por todo o micro-ROS do firmware: conecta ao agente
 * e mantém apenas dois pontos de troca com o PC, subscrição de
 * /reactive_nav/sensor_frame (RX) e publicação de /stm32/cmd_vel (TX).
 */

#ifndef COMMUNICATION_TASK_H
#define COMMUNICATION_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

void communication_task_run(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* COMMUNICATION_TASK_H */
