/*
 * File: application.c
 *
 * Cria as filas compartilhadas e inicia as tasks de comunicação e
 * controle. Chamada uma vez por main.c, antes de osKernelStart()
 */

#include "application.h"
#include "cmsis_os.h"
#include "communication_task.h"
#include "controller_task.h"
#include "main.h"

QueueHandle_t g_sensor_frame_queue = NULL;
QueueHandle_t g_control_result_queue = NULL;

TaskHandle_t g_controller_task_handle = NULL;
TaskHandle_t g_communication_task_handle = NULL;

/* Pilha da task de comunicação: herda o tamanho usado pela antiga
 * defaultTask p/ rodar micro-ROS sozinha -- é a mais pesada em uso de pilha. */
static const osThreadAttr_t communication_task_attributes = {
    .name = "CommTask",
    .stack_size = 3200 * 4,
    .priority = (osPriority_t) osPriorityAboveNormal,
};

static const osThreadAttr_t controller_task_attributes = {
    .name = "ControllerTask",
    .stack_size = 768 * 4,
    .priority = (osPriority_t) osPriorityNormal,
};

void reactive_nav_init(void)
{
  /* g_sensor_frame_queue / g_control_result_queue: "último valor",
   * tamanho 1, sempre sobrescrito -- nunca acumula atraso. */
  g_sensor_frame_queue = xQueueCreate(1, sizeof(SensorFrame_t));
  g_control_result_queue = xQueueCreate(1, sizeof(ControlResult_t));

  osThreadId_t comm_id = osThreadNew(communication_task_run, NULL, &communication_task_attributes);
  osThreadId_t ctrl_id = osThreadNew(controller_task_run, NULL, &controller_task_attributes);

  /* osThreadId_t e TaskHandle_t são o mesmo ponteiro e armazenado
   * nativamente p/ resource_telemetry.c. */
  g_communication_task_handle = (TaskHandle_t) comm_id;
  g_controller_task_handle = (TaskHandle_t) ctrl_id;
}
