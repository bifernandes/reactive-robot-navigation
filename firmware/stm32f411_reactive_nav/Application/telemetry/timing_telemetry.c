/*
 * File: timing_telemetry.c
 */

#include "timing_telemetry.h"

#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>

extern uint32_t SystemCoreClock;

static bool s_has_prev_cycle = false;
static uint32_t s_prev_cycle = 0U;

static uint32_t s_sample_count = 0U;
static float s_mean_ms = 0.0f;
static float s_m2_ms2 = 0.0f; 
static float s_peak_ms = 0.0f;
static uint32_t s_deadline_miss_count = 0U;

static bool s_has_compute_start = false;
static uint32_t s_compute_start_cycle = 0U;
static uint32_t s_compute_sample_count = 0U;
static float s_compute_mean_us = 0.0f;
static float s_compute_m2_us2 = 0.0f;
static float s_compute_peak_us = 0.0f;

void timing_telemetry_init(void)
{
  taskENTER_CRITICAL();
  s_has_prev_cycle = false;
  s_prev_cycle = 0U;
  s_sample_count = 0U;
  s_mean_ms = 0.0f;
  s_m2_ms2 = 0.0f;
  s_peak_ms = 0.0f;
  s_deadline_miss_count = 0U;
  s_has_compute_start = false;
  s_compute_start_cycle = 0U;
  s_compute_sample_count = 0U;
  s_compute_mean_us = 0.0f;
  s_compute_m2_us2 = 0.0f;
  s_compute_peak_us = 0.0f;
  taskEXIT_CRITICAL();
}

void timing_telemetry_record_loop_entry(void)
{
  uint32_t now_cycle = DWT->CYCCNT;

  if (!s_has_prev_cycle)
  {
    s_prev_cycle = now_cycle;
    s_has_prev_cycle = true;
    return;
  }

  uint32_t delta_cycles = now_cycle - s_prev_cycle;
  s_prev_cycle = now_cycle;

  float period_ms = (1000.0f * (float)delta_cycles) / (float)SystemCoreClock;

  taskENTER_CRITICAL();
  s_sample_count++;
  float delta = period_ms - s_mean_ms;
  s_mean_ms += delta / (float)s_sample_count;
  float delta2 = period_ms - s_mean_ms;
  s_m2_ms2 += delta * delta2;

  if (period_ms > s_peak_ms)
  {
    s_peak_ms = period_ms;
  }

  if (period_ms > (float)TIMING_TELEMETRY_MISS_THRESHOLD_MS)
  {
    s_deadline_miss_count++;
  }

  taskEXIT_CRITICAL();
}

void timing_telemetry_record_compute_start(void)
{
  /* No critical section here: only stores the reference for this
   * same task/iteration's own delta calc in _end() -- no concurrency
   * possible between these two calls. */
  s_compute_start_cycle = DWT->CYCCNT;
  s_has_compute_start = true;
}

void timing_telemetry_record_compute_end(void)
{
  if (!s_has_compute_start)
  {
    return;
  }
  s_has_compute_start = false;

  uint32_t now_cycle = DWT->CYCCNT;
  uint32_t delta_cycles = now_cycle - s_compute_start_cycle;
  float compute_us = (1000000.0f * (float)delta_cycles) / (float)SystemCoreClock;

  taskENTER_CRITICAL();

  s_compute_sample_count++;
  float delta = compute_us - s_compute_mean_us;
  s_compute_mean_us += delta / (float)s_compute_sample_count;
  float delta2 = compute_us - s_compute_mean_us;
  s_compute_m2_us2 += delta * delta2;

  if (compute_us > s_compute_peak_us)
  {
    s_compute_peak_us = compute_us;
  }

  taskEXIT_CRITICAL();
}

void timing_telemetry_sample(float out_fields[TIMING_TELEMETRY_FIELD_COUNT])
{
  taskENTER_CRITICAL();
  uint32_t n = s_sample_count;
  float mean_ms = s_mean_ms;
  float m2_ms2 = s_m2_ms2;
  float peak_ms = s_peak_ms;
  uint32_t miss_count = s_deadline_miss_count;
  uint32_t compute_n = s_compute_sample_count;
  float compute_mean_us = s_compute_mean_us;
  float compute_m2_us2 = s_compute_m2_us2;
  float compute_peak_us = s_compute_peak_us;
  taskEXIT_CRITICAL();

  out_fields[0] = mean_ms;
  out_fields[1] = (n > 1U) ? sqrtf(m2_ms2 / (float)(n - 1U)) : 0.0f;
  out_fields[2] = peak_ms;
  out_fields[3] = (float)miss_count;
  out_fields[4] = (float)n;
  out_fields[5] = compute_mean_us;
  out_fields[6] = (compute_n > 1U) ? sqrtf(compute_m2_us2 / (float)(compute_n - 1U)) : 0.0f;
  out_fields[7] = compute_peak_us;
  out_fields[8] = (float)compute_n;
}
