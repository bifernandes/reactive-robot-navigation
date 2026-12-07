/*
 * File: timing_telemetry.h
 */

#ifndef TIMING_TELEMETRY_H
#define TIMING_TELEMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define TIMING_TELEMETRY_FIELD_COUNT 9U
#define TIMING_TELEMETRY_NOMINAL_PERIOD_MS 50U
#define TIMING_TELEMETRY_MISS_THRESHOLD_MS \
  ((TIMING_TELEMETRY_NOMINAL_PERIOD_MS * 11U) / 10U)

void timing_telemetry_init(void);
void timing_telemetry_record_loop_entry(void);
void timing_telemetry_record_compute_start(void);
void timing_telemetry_record_compute_end(void);
void timing_telemetry_sample(float out_fields[TIMING_TELEMETRY_FIELD_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* TIMING_TELEMETRY_H */
