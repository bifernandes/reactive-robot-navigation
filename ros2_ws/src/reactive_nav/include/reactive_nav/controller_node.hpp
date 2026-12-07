#ifndef CONTROLLER_NODE_HPP
#define CONTROLLER_NODE_HPP

#include <string>
#include <optional>
#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <reactive_nav/msg/sensor_frame.hpp>

#include "apf_controller.h"

class ControllerNode : public rclcpp::Node {
public:
  ControllerNode();

private:
  void sensor_frame_callback(const reactive_nav::msg::SensorFrame::SharedPtr msg);
  void control_timer_callback();

  // E/S do ROS
  rclcpp::Subscription<reactive_nav::msg::SensorFrame>::SharedPtr sensor_frame_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  // [comm_latency_in_ms, compute_exec_time_us, loop_period_ms, frame_is_new]
  // Publicado só no lado SIL; o firmware HIL não publica telemetria equivalente.
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr control_loop_timing_pub_;

  std::string cmd_vel_frame_id_;

  rclcpp::TimerBase::SharedPtr control_timer_;
  std::optional<InputSensorData_t> last_sensor_input_;
  rclcpp::Time last_sensor_stamp_;
  double max_sensor_age_sec_{0.15};
  bool sensor_ever_received_{false};

  // Último sensor_frame consumido (hora local de chegada); mesma semântica de
  // rx_tick em controller_task.c no lado HIL. frame_is_new = mudou desde a última iteração.
  rclcpp::Time last_consumed_sensor_stamp_;
  bool has_consumed_sensor_stamp_{false};

  // Latência de comunicação sensor_packer_node -> controller_node (DDS entre
  // processos); 0.0f = nenhum sensor_frame recebido ainda.
  float last_comm_latency_in_ms_{0.0f};

  // Período real do laço de controle (jitter), via relógio monotônico,
  // independente de use_sim_time.
  std::chrono::steady_clock::time_point last_loop_wall_tp_{};
  bool has_last_loop_wall_tp_{false};

  InputControlParams_t control_params_{};
};

#endif  // CONTROLLER_NODE_HPP
