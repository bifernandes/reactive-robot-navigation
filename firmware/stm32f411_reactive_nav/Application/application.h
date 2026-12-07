/*
 * File: application.h
 *
 */

#ifndef APPLICATION_H
#define APPLICATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#define SENSOR_FRAME_FEATURE_COUNT 32U

typedef struct {
    float data[SENSOR_FRAME_FEATURE_COUNT];
    uint32_t rx_tick;
    bool valid;
} SensorFrame_t;

typedef struct {
    float vel_linear;
    float vel_angular;
    uint8_t status;
    uint32_t tick;
} ControlResult_t;

extern QueueHandle_t g_sensor_frame_queue;
extern QueueHandle_t g_control_result_queue;

extern TaskHandle_t g_controller_task_handle;
extern TaskHandle_t g_communication_task_handle;
void reactive_nav_init(void);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_H */
