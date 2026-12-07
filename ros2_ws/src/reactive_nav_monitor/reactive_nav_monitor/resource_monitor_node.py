#!/usr/bin/env python3
"""
Amostra o uso de CPU/memoria do processo `controller_node` (no' ROS 2
em C++) localmente via psutil e publica [cpu_percent, memoria_rss_mb] em
/reactive_nav/resource_usage, para que episode_monitor_node persista essas
colunas no episodes_summary.csv.
"""
import psutil
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class ResourceMonitorNode(Node):

    def __init__(self):
        super().__init__('resource_monitor_node')

        self.declare_parameter('controller_process_match', 'controller_node')
        self.declare_parameter('output_topic', '/reactive_nav/resource_usage')
        self.declare_parameter('sample_rate_hz', 2.0)

        self._process_match = str(self.get_parameter('controller_process_match').value)

        output_topic = self.get_parameter('output_topic').value
        self._publisher = self.create_publisher(Float32MultiArray, output_topic, 10)

        self._psutil_process = None

        sample_rate_hz = float(self.get_parameter('sample_rate_hz').value)
        self.create_timer(1.0 / sample_rate_hz, self._on_sil_sample_tick)

    def _find_controller_process(self):
        """Localiza o processo do controlador pelo cmdline (name() é truncado
        em 15 caracteres, nunca comparar direto com o nome completo)."""
        for proc in psutil.process_iter(['pid', 'name', 'cmdline']):
            try:
                cmdline = proc.info.get('cmdline') or []
                if any(self._process_match in part for part in cmdline):
                    return psutil.Process(proc.info['pid'])
                name = proc.info.get('name') or ''
                if name and self._process_match.startswith(name):
                    return psutil.Process(proc.info['pid'])
            except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
                continue
        return None

    def _on_sil_sample_tick(self):
        if self._psutil_process is None or not self._psutil_process.is_running():
            self._psutil_process = self._find_controller_process()
            if self._psutil_process is None:
                return
            # Prime: a primeira chamada de cpu_percent sempre retorna 0.0
            # (precisa de um intervalo de referência).
            self._psutil_process.cpu_percent(interval=None)
            return

        try:
            # Não normalizado por cpu_count(): mesma convenção do top/htop,
            # pode passar de 100% se usar mais de um núcleo.
            cpu_percent = self._psutil_process.cpu_percent(interval=None)
            memory_rss_mb = self._psutil_process.memory_info().rss / (1024.0 * 1024.0)
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            self._psutil_process = None
            return

        self._publish(cpu_percent, memory_rss_mb)

    def _publish(self, cpu_percent, memory_metric):
        msg = Float32MultiArray()
        msg.data = [float(cpu_percent), float(memory_metric)]
        self._publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ResourceMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
