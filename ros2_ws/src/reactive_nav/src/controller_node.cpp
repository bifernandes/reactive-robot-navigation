#include "reactive_nav/controller_node.hpp"
#include <chrono>
#include <algorithm>

ControllerNode::ControllerNode() : rclcpp::Node("controller_node") {
  this->declare_parameter<std::string>("sensor_frame_topic", "/reactive_nav/sensor_frame");
  this->declare_parameter<std::string>("cmd_vel_topic", "/a200_0000/cmd_vel");
  this->declare_parameter<std::string>("cmd_vel_frame_id", "a200_0000/base_link");

  input_control_params_init_defaults(&control_params_);
  this->declare_parameter<double>("k_att", static_cast<double>(control_params_.apf_params.k_att));
  this->declare_parameter<double>("k_rep", static_cast<double>(control_params_.apf_params.k_rep));
  this->declare_parameter<double>("d0", static_cast<double>(control_params_.apf_params.d0));
  this->declare_parameter<double>("linear_gain", static_cast<double>(control_params_.linear_gain));
  this->declare_parameter<double>("angular_gain", static_cast<double>(control_params_.angular_gain));
  this->declare_parameter<double>("control_frequency_hz", 20.0);
  this->declare_parameter<double>("max_sensor_age_sec", 0.15);

  const std::string sensor_frame_topic = this->get_parameter("sensor_frame_topic").as_string();
  const std::string cmd_vel_topic = this->get_parameter("cmd_vel_topic").as_string();
  cmd_vel_frame_id_ = this->get_parameter("cmd_vel_frame_id").as_string();

  /* Nenhuma validação é aplicada: o valor do parâmetro passa direto ao
     controlador, mesmo se negativo, zero, NaN ou infinito. */
  control_params_.apf_params.k_att = static_cast<float>(this->get_parameter("k_att").as_double());
  control_params_.apf_params.k_rep = static_cast<float>(this->get_parameter("k_rep").as_double());
  control_params_.apf_params.d0 = static_cast<float>(this->get_parameter("d0").as_double());
  control_params_.linear_gain = static_cast<float>(this->get_parameter("linear_gain").as_double());
  control_params_.angular_gain = static_cast<float>(this->get_parameter("angular_gain").as_double());

  double control_frequency_hz = this->get_parameter("control_frequency_hz").as_double();
  if (control_frequency_hz <= 0.0) {
    RCLCPP_WARN(this->get_logger(),
                "Parametro 'control_frequency_hz' invalido (%f), usando default 20.0 Hz.",
                control_frequency_hz);
    control_frequency_hz = 20.0;
  }
  max_sensor_age_sec_ = this->get_parameter("max_sensor_age_sec").as_double();

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
      cmd_vel_topic, rclcpp::QoS(10));
  control_loop_timing_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
      "/reactive_nav/control_loop_timing", rclcpp::QoS(10));

  sensor_frame_sub_ = this->create_subscription<reactive_nav::msg::SensorFrame>(
      sensor_frame_topic, rclcpp::QoS(10),
      std::bind(&ControllerNode::sensor_frame_callback, this, std::placeholders::_1));

  // create_timer (não create_wall_timer): respeita use_sim_time para o laço
  // seguir o tempo simulado da missão; a medição de jitter abaixo usa steady_clock de propósito.
  const auto control_period =
      std::chrono::duration<double>(1.0 / control_frequency_hz);
  control_timer_ = this->create_timer(
      std::chrono::duration_cast<std::chrono::duration<double>>(control_period),
      std::bind(&ControllerNode::control_timer_callback, this));
}

void ControllerNode::sensor_frame_callback(const reactive_nav::msg::SensorFrame::SharedPtr msg) {
  constexpr size_t kExpectedSize = LIDAR_SECTOR_COUNT + 2;  // setores do lidar + goal(2)
  if (msg->data.size() != kExpectedSize) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "sensor_frame recebido com tamanho invalido (%zu), esperado %zu.",
                         msg->data.size(), kExpectedSize);
    return;
  }

  InputSensorData_t input{};
  size_t idx = 0;
  for (size_t i = 0; i < LIDAR_SECTOR_COUNT; ++i) {
    input.lidar_sector_ranges[i] = msg->data[idx++];
  }
  input.goal_relative_x = msg->data[idx++];
  input.goal_relative_y = msg->data[idx++];

  last_sensor_input_ = input;
  last_sensor_stamp_ = this->now();
  sensor_ever_received_ = true;

  // Latência de comunicação sensor_packer_node -> controller_node: compara
  // msg->header.stamp (publicado por sensor_packer_node.py) com this->now().
  const double comm_latency_in_sec = (this->now() - rclcpp::Time(msg->header.stamp)).seconds();
  if (comm_latency_in_sec >= 0.0) {
    last_comm_latency_in_ms_ = static_cast<float>(comm_latency_in_sec * 1000.0);
  }
}

void ControllerNode::control_timer_callback() {
  // Período real do laço (jitter) via relógio monotônico; não usa tempo simulado
  // para não confundir jitter de agendamento com o avanço do clock simulado.
  const auto loop_start_wall = std::chrono::steady_clock::now();
  float loop_period_ms = 0.0f;
  if (has_last_loop_wall_tp_) {
    loop_period_ms = std::chrono::duration<float, std::milli>(
        loop_start_wall - last_loop_wall_tp_).count();
  }
  last_loop_wall_tp_ = loop_start_wall;
  has_last_loop_wall_tp_ = true;

  const bool stale = !sensor_ever_received_ ||
      ((this->now() - last_sensor_stamp_).seconds() > max_sensor_age_sec_);

  // frame_is_new: compara last_sensor_stamp_ (hora local de chegada em
  // sensor_frame_callback) com o valor salvo na iteração anterior.
  const bool frame_is_new = sensor_ever_received_ &&
      (!has_consumed_sensor_stamp_ || last_sensor_stamp_ != last_consumed_sensor_stamp_);
  if (sensor_ever_received_) {
    last_consumed_sensor_stamp_ = last_sensor_stamp_;
    has_consumed_sensor_stamp_ = true;
  }

  // Tempo de execução isolado de apf_control(); zero quando o frame está
  // desatualizado e apf_control() não roda neste ciclo.
  float exec_time_us = 0.0f;

  if (stale) {
    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = this->now();
    out.header.frame_id = cmd_vel_frame_id_;
    out.twist.linear.x = 0.0;
    out.twist.angular.z = 0.0;
    cmd_vel_pub_->publish(out);
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "sensor_frame desatualizado ou nunca recebido; comandando parada "
                         "como fail-safe.");
  } else {
    const auto compute_start = std::chrono::steady_clock::now();
    const OutputCmdVel_t cmd = apf_control(&(*last_sensor_input_), &control_params_);
    const auto compute_end = std::chrono::steady_clock::now();
    exec_time_us =
        std::chrono::duration<float, std::micro>(compute_end - compute_start).count();

    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = this->now();
    out.header.frame_id = cmd_vel_frame_id_;
    out.twist.linear.x = cmd.vel_linear;
    out.twist.angular.z = cmd.vel_angular;
    cmd_vel_pub_->publish(out);
  }

  // Publicado em toda iteração do timer, mesmo com frame desatualizado e
  // exec_time_us em 0 -- mede o laço em si, não só o que ele produz.
  std_msgs::msg::Float32MultiArray timing_msg;
  timing_msg.data = {last_comm_latency_in_ms_, exec_time_us, loop_period_ms,
                      frame_is_new ? 1.0f : 0.0f};
  control_loop_timing_pub_->publish(timing_msg);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControllerNode>());
  rclcpp::shutdown();
  return 0;
}
