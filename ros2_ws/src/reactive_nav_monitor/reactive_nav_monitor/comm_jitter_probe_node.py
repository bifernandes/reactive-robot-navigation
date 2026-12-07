#!/usr/bin/env python3
"""Mede o jitter de comunicação (ping-pong) com o firmware via
/reactive_nav/comm_ping e comm_pong, publicando o RTT em comm_rtt_ms; só faz sentido em HIL."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Int32


class CommJitterProbeNode(Node):

    def __init__(self):
        super().__init__('comm_jitter_probe_node')

        self.declare_parameter('ping_topic', '/reactive_nav/comm_ping')
        self.declare_parameter('pong_topic', '/reactive_nav/comm_pong')
        self.declare_parameter('rtt_topic', '/reactive_nav/comm_rtt_ms')
        self.declare_parameter('ping_rate_hz', 5.0)
        self.declare_parameter('pending_timeout_sec', 1.0)
        self.declare_parameter('max_pending', 50)

        ping_topic = self.get_parameter('ping_topic').value
        pong_topic = self.get_parameter('pong_topic').value
        rtt_topic = self.get_parameter('rtt_topic').value
        ping_rate_hz = float(self.get_parameter('ping_rate_hz').value)
        self._pending_timeout_sec = float(self.get_parameter('pending_timeout_sec').value)
        self._max_pending = int(self.get_parameter('max_pending').value)

        self._ping_publisher = self.create_publisher(Int32, ping_topic, 10)
        self._rtt_publisher = self.create_publisher(Float32, rtt_topic, 10)
        self.create_subscription(Int32, pong_topic, self._on_pong, 10)

        self._seq = 0
        # seq -> instante de envio (rclpy.time.Time), usando o relógio deste
        # processo nos dois lados, sem depender de sincronismo com o STM32.
        self._pending = {}

        self.create_timer(1.0 / ping_rate_hz, self._on_ping_tick)

    def _on_ping_tick(self):
        self._prune_stale()
        if len(self._pending) >= self._max_pending:
            # Fila de pendentes saturada (eco parou de chegar); para de acumular até
            # esvaziar, para uma falha real de comunicação não virar só RTT alto.
            return

        self._seq = (self._seq + 1) % 2_147_483_647
        self._pending[self._seq] = self.get_clock().now()

        msg = Int32()
        msg.data = self._seq
        self._ping_publisher.publish(msg)

    def _on_pong(self, msg: Int32):
        sent_at = self._pending.pop(msg.data, None)
        if sent_at is None:
            # Eco atrasado (já descartado por _prune_stale) ou duplicado; descarta
            # sem contar como amostra, para não misturar com o envio original.
            return

        rtt_ms = (self.get_clock().now() - sent_at).nanoseconds / 1.0e6
        rtt_msg = Float32()
        rtt_msg.data = float(rtt_ms)
        self._rtt_publisher.publish(rtt_msg)

    def _prune_stale(self):
        now = self.get_clock().now()
        timeout_ns = int(self._pending_timeout_sec * 1.0e9)
        stale_seqs = [
            seq for seq, sent_at in self._pending.items()
            if (now - sent_at).nanoseconds > timeout_ns
        ]
        for seq in stale_seqs:
            del self._pending[seq]


def main(args=None):
    rclpy.init(args=args)
    node = CommJitterProbeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
