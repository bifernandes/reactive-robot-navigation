#!/usr/bin/env python3
"""Watchdog de segurança exclusivo do caminho HIL: repassa /stm32/cmd_vel -> cmd_vel_topic
e zera o comando se a placa parar de publicar por mais de watchdog_timeout_sec (não usado no SIL).
"""
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


class Stm32CmdVelWatchdog(Node):

    def __init__(self):
        super().__init__('stm32_cmd_vel_watchdog')

        self.declare_parameter('input_topic', '/stm32/cmd_vel')
        self.declare_parameter('output_topic', '/a200_0000/cmd_vel')
        self.declare_parameter('frame_id', 'a200_0000/base_link')
        self.declare_parameter('watchdog_timeout_sec', 0.3)
        self.declare_parameter('check_rate_hz', 10.0)
        # Sufixo usado só no header.frame_id do cmd_vel zero por timeout; é como
        # episode_monitor_node distingue um comando real do fail-safe no mesmo tópico.
        self._failsafe_frame_suffix = '#watchdog_failsafe'

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self._frame_id = self.get_parameter('frame_id').value
        self._timeout = float(self.get_parameter('watchdog_timeout_sec').value)
        rate_hz = float(self.get_parameter('check_rate_hz').value)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub = self.create_publisher(TwistStamped, output_topic, qos)
        self.create_subscription(TwistStamped, input_topic, self._on_stm32, qos)

        self._last_received = self.get_clock().now()

        self.create_timer(1.0 / rate_hz, self._check_watchdog)

        self.get_logger().info(
            f'stm32_cmd_vel_watchdog ready: {input_topic} -> {output_topic} '
            f'(timeout={self._timeout}s)')

    def _on_stm32(self, msg: TwistStamped):
        self._last_received = self.get_clock().now()
        # Não sobrescrever msg.header.stamp: já vem do firmware com o instante em que
        # apf_control() terminou, usado na comparação de latência SIL/HIL.
        msg.header.frame_id = self._frame_id
        self._pub.publish(msg)

    def _check_watchdog(self):
        age = (self.get_clock().now() - self._last_received).nanoseconds / 1e9
        if age > self._timeout:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            # Marcado como fail-safe (ver _failsafe_frame_suffix em __init__) para
            # episode_monitor_node não contar isso como tráfego real do controlador.
            msg.header.frame_id = self._frame_id + self._failsafe_frame_suffix
            self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Stm32CmdVelWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
