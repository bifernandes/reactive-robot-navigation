/*
 * File: resource_telemetry.c
 */

#include "resource_telemetry.h"

#include "FreeRTOS.h"
#include "task.h"
#include "stm32f4xx.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

extern size_t xPortGetFreeHeapSizeMicroROS(void);
extern size_t xPortGetMinimumEverFreeHeapSizeMicroROS(void);

#define RESOURCE_TELEMETRY_MAX_TASKS 8U
#define RESOURCE_TELEMETRY_STACK_MIN_SENTINEL 0xFFFFFFFFU

static TaskHandle_t s_controller_handle = NULL;
static TaskHandle_t s_communication_handle = NULL;

static bool s_has_prev_sample = false;
static uint32_t s_prev_total_run_time = 0U;
static uint32_t s_prev_controller_run_time = 0U;
static uint32_t s_prev_communication_run_time = 0U;
static uint32_t s_prev_idle_run_time = 0U;

static uint32_t s_stack_min_controller = RESOURCE_TELEMETRY_STACK_MIN_SENTINEL;
static uint32_t s_stack_min_communication = RESOURCE_TELEMETRY_STACK_MIN_SENTINEL;

void vConfigureTimerForRunTimeStats(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void resource_telemetry_init(TaskHandle_t controller_task_handle,
                              TaskHandle_t communication_task_handle)
{
  s_controller_handle = controller_task_handle;
  s_communication_handle = communication_task_handle;

  s_has_prev_sample = false;
  s_prev_total_run_time = 0U;
  s_prev_controller_run_time = 0U;
  s_prev_communication_run_time = 0U;
  s_prev_idle_run_time = 0U;

  s_stack_min_controller = RESOURCE_TELEMETRY_STACK_MIN_SENTINEL;
  s_stack_min_communication = RESOURCE_TELEMETRY_STACK_MIN_SENTINEL;
}

static void update_stack_min(TaskHandle_t handle, uint32_t *min_words)
{
  if (handle == NULL)
  {
    return;
  }

  UBaseType_t current = uxTaskGetStackHighWaterMark(handle);
  if ((uint32_t)current < *min_words)
  {
    *min_words = (uint32_t)current;
  }
}

void resource_telemetry_sample(float out_fields[RESOURCE_TELEMETRY_FIELD_COUNT])
{
  memset(out_fields, 0, RESOURCE_TELEMETRY_FIELD_COUNT * sizeof(float));

#if !RESOURCE_TELEMETRY_PUBLISH_ENABLED

  return;
#else
  if (s_controller_handle == NULL || s_communication_handle == NULL)
  {
    return;
  }

  update_stack_min(s_controller_handle, &s_stack_min_controller);
  update_stack_min(s_communication_handle, &s_stack_min_communication);

  static TaskStatus_t task_status[RESOURCE_TELEMETRY_MAX_TASKS];
  uint32_t total_run_time = 0U;
  UBaseType_t n_tasks = uxTaskGetSystemState(task_status, RESOURCE_TELEMETRY_MAX_TASKS,
                                              &total_run_time);

  TaskHandle_t idle_handle = xTaskGetIdleTaskHandle();

  uint32_t controller_run_time = 0U;
  uint32_t communication_run_time = 0U;
  uint32_t idle_run_time = 0U;
  bool found_controller = false;
  bool found_communication = false;
  bool found_idle = false;

  for (UBaseType_t i = 0; i < n_tasks; i++)
  {
    TaskHandle_t h = task_status[i].xHandle;
    if (h == s_controller_handle)
    {
      controller_run_time = task_status[i].ulRunTimeCounter;
      found_controller = true;
    }
    else if (h == s_communication_handle)
    {
      communication_run_time = task_status[i].ulRunTimeCounter;
      found_communication = true;
    }
    else if (idle_handle != NULL && h == idle_handle)
    {
      idle_run_time = task_status[i].ulRunTimeCounter;
      found_idle = true;
    }
  }

  if (s_has_prev_sample)
  {
    uint32_t total_delta = total_run_time - s_prev_total_run_time;

    if (total_delta > 0U)
    {
      if (found_controller)
      {
        uint32_t delta = controller_run_time - s_prev_controller_run_time;
        out_fields[0] = (100.0f * (float)delta) / (float)total_delta;
      }
      if (found_communication)
      {
        uint32_t delta = communication_run_time - s_prev_communication_run_time;
        out_fields[1] = (100.0f * (float)delta) / (float)total_delta;
      }
      if (found_idle)
      {
        uint32_t delta = idle_run_time - s_prev_idle_run_time;
        out_fields[2] = (100.0f * (float)delta) / (float)total_delta;
      }
    }
  }

  out_fields[3] = (float)s_stack_min_controller;
  out_fields[4] = (float)s_stack_min_communication;

  out_fields[5] = (float)xPortGetFreeHeapSize();
  out_fields[6] = (float)xPortGetMinimumEverFreeHeapSize();

  out_fields[7] = (float)xPortGetFreeHeapSizeMicroROS();
  out_fields[8] = (float)xPortGetMinimumEverFreeHeapSizeMicroROS();

  s_prev_total_run_time = total_run_time;
  s_prev_controller_run_time = controller_run_time;
  s_prev_communication_run_time = communication_run_time;
  s_prev_idle_run_time = idle_run_time;
  s_has_prev_sample = true;
#endif /* RESOURCE_TELEMETRY_PUBLISH_ENABLED */
}
