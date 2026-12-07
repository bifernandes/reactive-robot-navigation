/*
 * File: controller_task.c
 *
 * Task que roda o controlador APF: decodifica o SensorFrame_t mais
 * recente e chama apf_control(), mesmo módulo e mesmos ganhos padrão
 * do controller_node.cpp (SIL), p/ comparação justa SIL vs HIL.
 *
 * Divergências esperadas: esta task faz polling (xQueuePeek) em vez do
 * loop de eventos DDS do SIL, e só publica cmd_vel quando o frame está
 * fresco o watchdog equivalente roda fora do firmware
 * (stm32_cmd_vel_watchdog.py), de propósito.
 */

#include "controller_task.h"
#include "application.h"
#include "apf_controller.h"
#include "main.h"
#include "timing_telemetry.h"

#include "cmsis_os.h"

/* application.h define SENSOR_FRAME_FEATURE_COUNT sem conhecer o
 * controlador; deve bater com REACTIVE_NAV_NUM_FEATURES. */
_Static_assert(SENSOR_FRAME_FEATURE_COUNT == REACTIVE_NAV_NUM_FEATURES,
               "SensorFrame_t.data[] (application.h) and InputSensorData_t "
               "(apf_controller.h) must have the same size");

/* Dados mais antigos que isso são descartados,mesma janela usada
 * em sensor_packer_node.py / reactive_nav_params.yaml */
#define SENSOR_FRAME_STALE_TIMEOUT_MS 500U

void controller_task_run(void *argument)
{
  (void)argument;

  /* Ganhos fixados uma vez a partir dos padrões do módulo*/
  InputControlParams_t control_params;
  input_control_params_init_defaults(&control_params);

  /* Período/jitter/deadline-miss desta task, via DWT->CYCCNT*/
  timing_telemetry_init();

  for (;;)
  {
    /* Deve ser a primeira coisa na iteração, senão trabalho anterior
     * inflaria o jitter medido com tempo de cômputo. */
    timing_telemetry_record_loop_entry();

    SensorFrame_t frame;
    bool got_frame = (g_sensor_frame_queue != NULL) &&
                      (xQueuePeek(g_sensor_frame_queue, &frame, pdMS_TO_TICKS(100)) == pdTRUE);

    uint32_t now_tick = osKernelGetTickCount();
    bool frame_fresh = got_frame && frame.valid &&
                        ((now_tick - frame.rx_tick) <= SENSOR_FRAME_STALE_TIMEOUT_MS);

    if (frame_fresh)
    {
      /* Mesmo layout do reactive_nav/sensor_frame consumido pelo
       * controller_node.cpp: setores do lidar + meta relativa */
      InputSensorData_t input;
      for (size_t s = 0; s < LIDAR_SECTOR_COUNT; s++)
      {
        input.lidar_sector_ranges[s] = frame.data[s];
      }
      input.goal_relative_x = frame.data[LIDAR_SECTOR_COUNT];
      input.goal_relative_y = frame.data[LIDAR_SECTOR_COUNT + 1];

      /* Tempo de execução isolado do apf_control(),complementa as
       * métricas que medem a iteração inteira do loop */
      timing_telemetry_record_compute_start();
      OutputCmdVel_t cmd = apf_control(&input, &control_params);
      timing_telemetry_record_compute_end();

      if (g_control_result_queue != NULL)
      {
        ControlResult_t result = {
            .vel_linear = cmd.vel_linear,
            .vel_angular = cmd.vel_angular,
            .status = 1U,
            .tick = now_tick,
        };
        xQueueOverwrite(g_control_result_queue, &result);
      }
    }
    /* Frame obsoleto/ausente*/

    osDelay(50);
  }
}
