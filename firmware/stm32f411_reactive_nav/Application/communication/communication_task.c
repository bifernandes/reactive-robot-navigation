/*
 * File: communication_task.c
 *
 * Toda a lógica micro-ROS do firmware: RX de /reactive_nav/sensor_frame
 * (fila "último valor" p/ controller task) e TX de /stm32/cmd_vel, além
 * de telemetria (/reactive_nav/resource_usage_stm32) e eco ping/pong
 * usado por comm_jitter_probe_node.py p/ medir RTT do transporte.
 */

#include "communication_task.h"
#include "application.h"
#include "microros_transport.h"
#include "resource_telemetry.h"
#include "timing_telemetry.h"

#include "main.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microxrcedds_c/config.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist_stamped.h>
#include <reactive_nav/msg/sensor_frame.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/int32.h>
#include <micro_ros_utilities/type_utilities.h>
#include <rosidl_runtime_c/string_functions.h>

#include <stdio.h>
#include <stdbool.h>
#include <string.h>

/* communication_task_run roda em ciclos de ~50ms (vTaskDelayUntil),
 * mesma cadência de /stm32/cmd_vel que o controller_node.cpp no SIL. */
#define COMMUNICATION_LOOP_PERIOD_MS 50U

/* Máquina de estados da conexão com o agente micro-ROS. */
typedef enum
{
  MICROROS_WAITING_AGENT,
  MICROROS_AGENT_AVAILABLE,
  MICROROS_AGENT_CONNECTED,
  MICROROS_AGENT_DISCONNECTED
} microros_agent_state_t;

static microros_agent_state_t agent_state = MICROROS_WAITING_AGENT;
/* Contagem acumulada (desde o boot) de quedas de sessão micro-ROS que
 * exigem reconexão completa -- métrica de robustez, só em HIL. */
static uint32_t s_microros_session_drop_count = 0U;
static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rclc_executor_t executor;

static rcl_subscription_t sensor_frame_subscriber;
static rcl_publisher_t cmd_vel_publisher;
/* Telemetria computacional -- reaproveita std_msgs/Float32MultiArray
 * no mesmo transporte micro-ROS já existente. */
static rcl_publisher_t resource_usage_publisher;

/* Par ping/pong p/ estimar jitter de comunicação sem relógio comum
 * entre STM32 e PC -- RTT agregado no lado ROS2 (episode_monitor_node.py). */
static rcl_subscription_t comm_ping_subscriber;
static rcl_publisher_t comm_pong_publisher;
static std_msgs__msg__Int32 comm_ping_msg;
static std_msgs__msg__Int32 comm_pong_msg;

/* O subscriber usa o MESMO tipo de mensagem publicado por
 * sensor_packer_node.py no PC. Um tipo diferente faria o DDS/XRCE
 * nunca casar publisher/subscriber -- robô fica parado sem erro. */
static reactive_nav__msg__SensorFrame sensor_frame_msg;
static geometry_msgs__msg__TwistStamped cmd_vel_msg;

/* Payload de /reactive_nav/resource_usage_stm32: concatena campos de
 * resource_telemetry.h, timing_telemetry.h e o contador de quedas de
 * sessão acima, num único Float32MultiArray estático (sem heap). */
#define MICROROS_SESSION_TELEMETRY_FIELD_COUNT 1U
#define TELEMETRY_FIELD_COUNT (RESOURCE_TELEMETRY_FIELD_COUNT + TIMING_TELEMETRY_FIELD_COUNT)
#define TOTAL_TELEMETRY_FIELD_COUNT (TELEMETRY_FIELD_COUNT + MICROROS_SESSION_TELEMETRY_FIELD_COUNT)
static std_msgs__msg__Float32MultiArray resource_usage_msg;
static float resource_usage_data_buffer[TOTAL_TELEMETRY_FIELD_COUNT];

/* Buffer estático p/ micro_ros_utilities -- sem heap. Reserva espaço
 * p/ o array de dados e o std_msgs/Header (stamp + frame_id). */
static uint8_t sensor_frame_buffer_mem[384];

/* Callback do subscriber roda no contexto do executor desta task.
 * Entrega uma cópia estruturada à controller task via fila. */
static void sensor_frame_callback(const void *msgin)
{
  const reactive_nav__msg__SensorFrame *frame =
      (const reactive_nav__msg__SensorFrame *)msgin;

  size_t raw_n = frame->data.size;
  size_t n = (raw_n > SENSOR_FRAME_FEATURE_COUNT) ? SENSOR_FRAME_FEATURE_COUNT : raw_n;

  SensorFrame_t snapshot;
  memset(&snapshot, 0, sizeof(snapshot));
  for (size_t i = 0; i < n; i++)
  {
    snapshot.data[i] = frame->data.data[i];
  }
  snapshot.rx_tick = osKernelGetTickCount();
  snapshot.valid = (n == SENSOR_FRAME_FEATURE_COUNT);

  if (g_sensor_frame_queue != NULL)
  {
    xQueueOverwrite(g_sensor_frame_queue, &snapshot);
  }

  if (raw_n > SENSOR_FRAME_FEATURE_COUNT)
  {
    printf("Warning: /reactive_nav/sensor_frame raw size %u exceeds %u, truncated (line %d)\n",
           (unsigned)raw_n, (unsigned)SENSOR_FRAME_FEATURE_COUNT, __LINE__);
  }
}

/* Eco imediato do ping, dentro do próprio callback do executor -- sem
 * fila nem controller task, p/ não contaminar a medição de RTT. */
static void comm_ping_callback(const void *msgin)
{
  const std_msgs__msg__Int32 *ping = (const std_msgs__msg__Int32 *)msgin;

  comm_pong_msg.data = ping->data;
  if (rcl_publish(&comm_pong_publisher, &comm_pong_msg, NULL) != RCL_RET_OK)
  {
    printf("Error publishing /reactive_nav/comm_pong (line %d)\n", __LINE__);
  }
}

/* Mesmo formato do SensorFrame, mas o tipo real publicado por
 * sensor_packer_node.py tem um std_msgs/Header com frame_id também. */
static bool init_sensor_frame_static(reactive_nav__msg__SensorFrame *msg,
                                      uint8_t *mem_buffer, size_t mem_buffer_size,
                                      size_t capacity)
{
  micro_ros_utilities_memory_rule_t rules[] = {
      {"data", capacity},
      {"header.frame_id", 16},
  };
  micro_ros_utilities_memory_conf_t conf = micro_ros_utilities_memory_conf_default;
  conf.rules = rules;
  conf.n_rules = sizeof(rules) / sizeof(rules[0]);
  conf.max_basic_type_sequence_capacity = capacity;

  return micro_ros_utilities_create_static_message_memory(
      ROSIDL_GET_MSG_TYPE_SUPPORT(reactive_nav, msg, SensorFrame),
      msg, conf, mem_buffer, mem_buffer_size);
}

static void microros_destroy_entities(void)
{
  rcl_ret_t rc;
  rc = rclc_executor_fini(&executor); (void)rc;
  rc = rcl_subscription_fini(&comm_ping_subscriber, &node); (void)rc;
  rc = rcl_publisher_fini(&comm_pong_publisher, &node); (void)rc;
  rc = rcl_subscription_fini(&sensor_frame_subscriber, &node); (void)rc;
  rc = rcl_publisher_fini(&resource_usage_publisher, &node); (void)rc;
  rc = rcl_publisher_fini(&cmd_vel_publisher, &node); (void)rc;
  rc = rcl_node_fini(&node); (void)rc;
  rc = rclc_support_fini(&support); (void)rc;
}

static bool microros_create_entities(void)
{
  rcl_ret_t rc;
  allocator = rcl_get_default_allocator();

  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK)
  {
    return false;
  }

  /* Nó/tópicos agnósticos de robô: o namespace de destino é decidido
   * no lado ROS 2 via remap/relay configurável, não no firmware. */
  if (rclc_node_init_default(&node, "stm32_reactive_nav_node", "", &support) != RCL_RET_OK)
  {
    rclc_support_fini(&support);
    return false;
  }

  /* TX: único publisher de controle do firmware -- cmd_vel calculado
   * pelo apf_controller. */
  if (rclc_publisher_init_default(
          &cmd_vel_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, TwistStamped),
          "/stm32/cmd_vel") != RCL_RET_OK)
  {
    goto fail_node;
  }

  /* TX: telemetria computacional -- reaproveita o mesmo canal
   * micro-ROS. Payload fixo, sem heap (buffer estático abaixo). */
  if (rclc_publisher_init_default(
          &resource_usage_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
          "/reactive_nav/resource_usage_stm32") != RCL_RET_OK)
  {
    goto fail_cmd_vel;
  }

  resource_usage_msg.data.data = resource_usage_data_buffer;
  resource_usage_msg.data.size = TOTAL_TELEMETRY_FIELD_COUNT;
  resource_usage_msg.data.capacity = TOTAL_TELEMETRY_FIELD_COUNT;

  /* TX: eco do ping -- reaproveita a mesma sessão/transporte micro-ROS. */
  if (rclc_publisher_init_default(
          &comm_pong_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
          "/reactive_nav/comm_pong") != RCL_RET_OK)
  {
    goto fail_resource_usage;
  }

  /* RX: ping do probe de jitter. Best-effort -- um probe perdido só
   * custa uma amostra de RTT a menos p/ o monitor. */
  if (rclc_subscription_init_best_effort(
          &comm_ping_subscriber, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
          "/reactive_nav/comm_ping") != RCL_RET_OK)
  {
    goto fail_comm_pong;
  }

  /* RX: sensor_frame. Best-effort: republicado continuamente, amostra
   * velha não vale a espera de handshake confiável. Tipo deve bater
   * exatamente com o que sensor_packer_node.py publica. */
  if (rclc_subscription_init_best_effort(
          &sensor_frame_subscriber, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(reactive_nav, msg, SensorFrame),
          "/reactive_nav/sensor_frame") != RCL_RET_OK)
  {
    goto fail_comm_ping_sub;
  }

  if (!init_sensor_frame_static(&sensor_frame_msg, sensor_frame_buffer_mem,
                                 sizeof(sensor_frame_buffer_mem), SENSOR_FRAME_FEATURE_COUNT))
  {
    goto fail_subscriber;
  }

  /* 2 handles do executor: sensor_frame_subscriber (loop de controle)
   * e comm_ping_subscriber (probe de jitter). */
  executor = rclc_executor_get_zero_initialized_executor();
  if (rclc_executor_init(&executor, &support.context, 2, &allocator) != RCL_RET_OK)
  {
    goto fail_subscriber;
  }

  if (rclc_executor_add_subscription(
          &executor, &sensor_frame_subscriber, &sensor_frame_msg,
          &sensor_frame_callback, ON_NEW_DATA) != RCL_RET_OK)
  {
    rclc_executor_fini(&executor);
    goto fail_subscriber;
  }

  if (rclc_executor_add_subscription(
          &executor, &comm_ping_subscriber, &comm_ping_msg,
          &comm_ping_callback, ON_NEW_DATA) != RCL_RET_OK)
  {
    rclc_executor_fini(&executor);
    goto fail_subscriber;
  }

  geometry_msgs__msg__TwistStamped__init(&cmd_vel_msg);
  rosidl_runtime_c__String__assign(&cmd_vel_msg.header.frame_id, "stm32_cmd_vel");

  /* Sincroniza o epoch (UTC) desta sessão micro-ROS com o relógio do
   * agente, uma vez por conexão. Falha aqui não impede a conexão --
   * só deixa rmw_uros_epoch_synchronized() falso. */
  if (rmw_uros_sync_session(1000) != RMW_RET_OK)
  {
    printf("Warning: rmw_uros_sync_session failed, /stm32/cmd_vel "
           "header.stamp stays zeroed until next sync (line %d)\n", __LINE__);
  }

  return true;

fail_subscriber:
  rc = rcl_subscription_fini(&sensor_frame_subscriber, &node); (void)rc;
fail_comm_ping_sub:
  rc = rcl_subscription_fini(&comm_ping_subscriber, &node); (void)rc;
fail_comm_pong:
  rc = rcl_publisher_fini(&comm_pong_publisher, &node); (void)rc;
fail_resource_usage:
  rc = rcl_publisher_fini(&resource_usage_publisher, &node); (void)rc;
fail_cmd_vel:
  rc = rcl_publisher_fini(&cmd_vel_publisher, &node); (void)rc;
fail_node:
  rc = rcl_node_fini(&node); (void)rc;
  rc = rclc_support_fini(&support); (void)rc;
  return false;
}

/* Publica o cmd_vel calculado pelo controller task neste ciclo,
 * equivalente ao TwistStamped publicado por controller_node.cpp no SIL.
 *
 * header.stamp carrega o epoch (UTC) sincronizado por
 * rmw_uros_sync_session(), não osKernelGetTickCount()/frame.rx_tick --
 * precisa estar na mesma referência de tempo do header.stamp do
 * sensor_frame p/ episode_monitor_node.py calcular e2e_latency.
 *
 * Enquanto não sincronizado, o stamp fica zero de propósito
 * (episode_monitor_node.py já trata isso como amostra inválida).
 *
 * Limitação: esse epoch é estimado por sincronização de sessão
 * micro-ROS, sujeito a deriva, e mede o loop completo
 * sensor->ROS2->micro-ROS->STM32->cmd_vel, não só o cálculo APF
 * (ver timing_telemetry p/ isolar só o cálculo). */
static void publish_control_result(const ControlResult_t *result)
{
  cmd_vel_msg.twist.linear.x = result->vel_linear;
  cmd_vel_msg.twist.linear.y = 0.0;
  cmd_vel_msg.twist.linear.z = 0.0;
  cmd_vel_msg.twist.angular.x = 0.0;
  cmd_vel_msg.twist.angular.y = 0.0;
  cmd_vel_msg.twist.angular.z = result->vel_angular;

  if (rmw_uros_epoch_synchronized())
  {
    int64_t epoch_ns = rmw_uros_epoch_nanos();
    cmd_vel_msg.header.stamp.sec = (int32_t)(epoch_ns / 1000000000LL);
    cmd_vel_msg.header.stamp.nanosec = (uint32_t)(epoch_ns % 1000000000LL);
  }
  else
  {
    cmd_vel_msg.header.stamp.sec = 0;
    cmd_vel_msg.header.stamp.nanosec = 0;
  }

  if (rcl_publish(&cmd_vel_publisher, &cmd_vel_msg, NULL) != RCL_RET_OK)
  {
    printf("Error publishing /stm32/cmd_vel (line %d)\n", __LINE__);
  }
}

/* Amostra e publica telemetria computacional/tem, chamada a ~1Hz
 * pelo loop MICROROS_AGENT_CONNECTED abaixo. */
static void publish_resource_usage(void)
{
  resource_telemetry_sample(resource_usage_data_buffer);
  timing_telemetry_sample(&resource_usage_data_buffer[RESOURCE_TELEMETRY_FIELD_COUNT]);
  /* Contador de quedas de sessão micro-ROS -- estado desta própria
   * task, não um recorte de outro módulo. */
  resource_usage_data_buffer[TELEMETRY_FIELD_COUNT] = (float)s_microros_session_drop_count;

#if RESOURCE_TELEMETRY_PUBLISH_ENABLED
  if (rcl_publish(&resource_usage_publisher, &resource_usage_msg, NULL) != RCL_RET_OK)
  {
    printf("Error publishing /reactive_nav/resource_usage_stm32 (line %d)\n", __LINE__);
  }
#endif /* build de comparação de overhead: com a flag em 0,
        * resource_telemetry_sample() já retorna sem ler nada. */
}

void communication_task_run(void *argument)
{
  (void)argument;

  /* Handles já configurados por reactive_nav_init() (application.c)
   * antes do scheduler iniciar, seguro registrar aqui no início. */
  resource_telemetry_init(g_controller_task_handle, g_communication_task_handle);

  rmw_uros_set_custom_transport(
      true, (void *)&huart2,
      cubemx_transport_open, cubemx_transport_close,
      cubemx_transport_write, cubemx_transport_read);

  rcl_allocator_t freertos_allocator = rcutils_get_zero_initialized_allocator();
  freertos_allocator.allocate = microros_allocate;
  freertos_allocator.deallocate = microros_deallocate;
  freertos_allocator.reallocate = microros_reallocate;
  freertos_allocator.zero_allocate = microros_zero_allocate;

  if (!rcutils_set_default_allocator(&freertos_allocator))
  {
    printf("Error on default allocators (line %d)\n", __LINE__);
  }

  /* Referência de deadline absoluto p/ vTaskDelayUntil, só avança
   * com precisão enquanto MICROROS_AGENT_CONNECTED; nos demais
   * estados o loop usa osDelay simples. */
  TickType_t next_wake_time = xTaskGetTickCount();
  uint32_t loop_count = 0;

  for (;;)
  {
    switch (agent_state)
    {
      case MICROROS_WAITING_AGENT:
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK)
        {
          agent_state = MICROROS_AGENT_AVAILABLE;
        }
        else
        {
          osDelay(500);
        }
        break;

      case MICROROS_AGENT_AVAILABLE:
        if (microros_create_entities())
        {
          loop_count = 0;
          agent_state = MICROROS_AGENT_CONNECTED;
        }
        else
        {
          microros_destroy_entities();
          agent_state = MICROROS_WAITING_AGENT;
          osDelay(500);
        }
        break;

      case MICROROS_AGENT_CONNECTED:
      {
        if ((loop_count % 20) == 0 && rmw_uros_ping_agent(100, 1) != RMW_RET_OK)
        {
          /* Sessão estava CONNECTED e caiu, diferente de uma falha
           * de microros_create_entities() na tentativa inicial. */
          s_microros_session_drop_count++;
          agent_state = MICROROS_AGENT_DISCONNECTED;
          break;
        }

        /* Entrega novas leituras do subscriber (sensor_frame_callback
         * roda aqui e enfileira p/ o controller). */
        rclc_executor_spin_some(&executor, 0);

        /* Drena o último resultado do controller task, sem bloquear
         * se nada disponível ainda, só ignora. */
        ControlResult_t result;
        if (g_control_result_queue != NULL &&
            xQueueReceive(g_control_result_queue, &result, 0) == pdTRUE)
        {
          publish_control_result(&result);
        }

        /* Telemetria de desempenho a ~1Hz, deslocada meio período do
         * ping do agente p/ não cair no mesmo tick. */
        if ((loop_count % 20) == 10)
        {
          publish_resource_usage();
        }

        loop_count++;
        break;
      }

      case MICROROS_AGENT_DISCONNECTED:
        microros_destroy_entities();
        loop_count = 0;
        agent_state = MICROROS_WAITING_AGENT;
        break;

      default:
        agent_state = MICROROS_WAITING_AGENT;
        break;
    }

    /* Deadline só é absoluto (absorvendo o tempo já gasto no corpo do
     * loop) enquanto conectado, onde a cadência de cmd_vel importa. */
    if (agent_state == MICROROS_AGENT_CONNECTED)
    {
      vTaskDelayUntil(&next_wake_time, pdMS_TO_TICKS(COMMUNICATION_LOOP_PERIOD_MS));
    }
    else
    {
      osDelay(50);
      next_wake_time = xTaskGetTickCount();
    }
  }
}
