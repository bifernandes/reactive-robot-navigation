/*
 * File: resource_telemetry.h
 *
 * Computational resource telemetry module (CPU and stack usage per task).
 *
 * Time source: DWT->CYCCNT (Cortex-M4 native cycle counter), wired as
 * portGET_RUN_TIME_COUNTER_VALUE() in FreeRTOSConfig.h. no dedicated
 * timer or external instrument (oscilloscope/logic analyzer) used.
 */

#ifndef RESOURCE_TELEMETRY_H
#define RESOURCE_TELEMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "task.h"

#define RESOURCE_TELEMETRY_PUBLISH_ENABLED 1
#define RESOURCE_TELEMETRY_FIELD_COUNT 9U

void vConfigureTimerForRunTimeStats(void);

void resource_telemetry_init(TaskHandle_t controller_task_handle,
                              TaskHandle_t communication_task_handle);

void resource_telemetry_sample(float out_fields[RESOURCE_TELEMETRY_FIELD_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* RESOURCE_TELEMETRY_H */
