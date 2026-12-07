#!/usr/bin/env python3
"""Monitor silencioso do episódio reactive_nav_sim (SIL/HIL): mede spawn, início do
controlador, frequências de publicação, performance de navegação e veredito SUCCESS/
FAILURE, gravando tudo em CSV sob `output_dir` (sem nenhuma saída no terminal)."""
import csv
import math
import os
import time
from collections import deque

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32, Float32MultiArray
from tf2_msgs.msg import TFMessage

from reactive_nav.msg import SensorFrame

from reactive_nav_monitor.sensor_frame_layout import (
    LIDAR_SECTOR_COUNT,
    SENSOR_FRAME_EXPECTED_SIZE,
)


def _mean_std(samples):
    n = len(samples)
    if n == 0:
        return 0.0, 0.0
    mean = sum(samples) / n
    if n < 2:
        return mean, 0.0
    variance = sum((s - mean) ** 2 for s in samples) / n
    return mean, math.sqrt(variance)


class _RateTracker:
    """Acumula períodos entre mensagens consecutivas para calcular frequência média,
    desvio (jitter) e contagem, como no jitter de um loop de controle embarcado."""

    def __init__(self, max_samples=4000):
        self._last_stamp = None
        self._periods = deque(maxlen=max_samples)
        self.message_count = 0

    def tick(self, now_sec):
        self.message_count += 1
        if self._last_stamp is not None:
            dt = now_sec - self._last_stamp
            if dt > 0.0:
                self._periods.append(dt)
        self._last_stamp = now_sec

    def frequency_stats(self):
        if not self._periods:
            return {'mean_hz': 0.0, 'std_hz': 0.0, 'min_hz': 0.0,
                    'max_hz': 0.0, 'jitter_ms': 0.0}
        # mean_hz vem do período médio (1/mean(periods)), não da média das frequências
        # instantâneas -- isso evita que um período muito pequeno (burst) distorça a média.
        # min_hz/max_hz continuam vindo das frequências instantâneas, de propósito.
        freqs = [1.0 / p for p in self._periods]
        mean_period, period_std = _mean_std(list(self._periods))
        mean_hz = (1.0 / mean_period) if mean_period > 0.0 else 0.0
        # propagação de erro de 1a ordem para f = 1/p: std_f ~= std_p * mean_hz^2
        std_hz = period_std * (mean_hz ** 2)
        return {
            'mean_hz': mean_hz,
            'std_hz': std_hz,
            'min_hz': min(freqs),
            'max_hz': max(freqs),
            'jitter_ms': period_std * 1000.0,
        }


# Teto de plausibilidade (s) para latências via diferença de timestamp; acima disso só
# ocorre com relógios dessincronizados -- amostras são descartadas, não entram na média.
COMM_LATENCY_PLAUSIBILITY_CEILING_SEC = 2.0

TIMESERIES_HEADER = [
    'episode_id', 'mode', 'world', 't_rel_sec', 'wall_clock_iso', 'event',
    'robot_x', 'robot_y', 'distance_to_goal_m', 'path_length_m',
    'min_obstacle_range_m', 'cmd_vel_linear', 'cmd_vel_angular',
    'sensor_frame_age_sec', 'sensor_frame_count', 'cmd_vel_count',
]

# O antigo SUMMARY_HEADER monolítico foi dividido em três CSVs por domínio
# (navegação, comunicação, performance do controlador), unidos por episode_id/mode/world.
# CONTROLLER_SUMMARY_HEADER é compartilhado por _sil.csv/_hil.csv (por self._mode);
# SUMMARY_HEADER/COMM_SUMMARY_HEADER ficam num único arquivo, SIL e HIL juntos.

SUMMARY_HEADER = [
    'episode_id', 'mode', 'world', 'outcome', 'failure_reason',
    # collision_occurred reflete o estado real ao final do episódio, independente do
    # 'outcome' (ex.: colidiu num setor do lidar mas depois alcançou o objetivo = SUCCESS).
    # Calculado só a partir das distâncias do lidar 2D, nunca de um sensor de colisão
    # do Gazebo (o lidar do husky é horizontal, não enxerga o chão).
    'collision_occurred',
    'time_to_spawn_sec', 'time_to_controller_start_sec',
    'mission_duration_sec', 'straight_line_distance_m', 'path_length_m',
    'path_efficiency', 'avg_linear_vel_mps', 'avg_angular_vel_radps',
    'goal_tolerance_m', 'final_distance_to_goal_m',
]

# episodes_comm_summary.csv: só o caminho de comunicação, isolado do resultado de
# navegação e do custo de computação do controlador.
COMM_SUMMARY_HEADER = [
    'episode_id', 'mode', 'world',
    'sensor_frame_freq_mean_hz', 'sensor_frame_freq_std_hz',
    'sensor_frame_jitter_ms', 'cmd_vel_freq_mean_hz', 'cmd_vel_freq_std_hz',
    'cmd_vel_jitter_ms',
    # comm_rtt: round-trip da sonda ping-pong (comm_jitter_probe_node.py -> comm_ping ->
    # ecoado por communication_task.c -> comm_pong), medido com o mesmo relógio local;
    # não depende de sincronismo de época com o STM32. Só existe em HIL.
    'comm_rtt_mean_ms', 'comm_rtt_std_ms', 'comm_rtt_peak_ms',
    'comm_rtt_sample_count',
    # *_count: mensagens realmente recebidas; *_expected_count = frequência nominal x
    # duração da missão; *_loss_pct é uma estimativa (sem número de sequência nas mensagens).
    'sensor_frame_count', 'sensor_frame_expected_count', 'sensor_frame_loss_pct',
    'cmd_vel_count', 'cmd_vel_expected_count', 'cmd_vel_loss_pct',
    # Detalhamento por estágio do pipeline, via timestamps embutidos (header.stamp),
    # nunca pelo horário de chegada no monitor -- isola o atraso real, não a defasagem.
    #
    # e2e: sensor_frame publicado -> cmd_vel publicado -- latência fim-a-fim do loop
    # de controle, sem contar a atuação do robô.
    'e2e_latency_mean_ms', 'e2e_latency_std_ms', 'e2e_latency_min_ms',
    'e2e_latency_max_ms', 'e2e_latency_sample_count',
    # comm_latency_in: sensor_frame publicado -> recebido pelo controlador, medido
    # pelo próprio controlador; isola o atraso de transporte do tempo de computação.
    'comm_latency_in_mean_ms', 'comm_latency_in_std_ms',
    'comm_latency_in_peak_ms', 'comm_latency_in_sample_count',
    # compute_time (tempo de execução de apf_control()) não entra aqui -- é custo de
    # computação, fica só em CONTROLLER_SUMMARY_HEADER.
    #
    # comm_latency_out: cmd_vel publicado -> chegada no tópico final, medido pelo
    # monitor como assinante do mesmo tópico que o robô consome -- isola a saída.
    'comm_latency_out_mean_ms', 'comm_latency_out_std_ms',
    'comm_latency_out_peak_ms', 'comm_latency_out_sample_count',
    # frame_new/repeated: do 4º elemento opcional de control_loop_timing;
    # frame_new_ratio perto de 1.0 = todo ciclo usou dado novo; baixo = transporte lento.
    'frame_new_count', 'frame_repeated_count', 'frame_new_ratio',
    'frame_is_new_sample_count',
    # Amostras de e2e_latency/comm_latency_out descartadas por violar
    # COMM_LATENCY_PLAUSIBILITY_CEILING_SEC; >0 indica dessincronismo de relógio em HIL.
    'e2e_latency_implausible_discarded_count',
    'comm_latency_out_implausible_discarded_count',
]

# episodes_controller_summary_sil/hil.csv: só a performance do controlador, isolada
# do transporte; gravado em dois arquivos separados, nunca misturando SIL e HIL.
CONTROLLER_SUMMARY_HEADER = [
    'episode_id', 'mode', 'world',
    'oscillation_count', 'min_obstacle_clearance_m',
    # compute_time: tempo de execução isolado de apf_control(), medido nos dois
    # modos -- isola o custo de computação do custo de comunicação.
    'compute_time_mean_us', 'compute_time_std_us', 'compute_time_peak_us',
    'compute_time_sample_count',
    # Período/jitter do loop de controle, nos dois modos: SIL via timer do nó
    # (wall clock), HIL via DWT/osKernelGetTickCount em controller_task.
    'controller_loop_period_mean_ms', 'controller_loop_period_jitter_ms',
    'controller_loop_period_peak_ms', 'controller_loop_period_sample_count',
    # controller_deadline_miss_count: iterações cujo período passou de
    # TIMING_TELEMETRY_MISS_THRESHOLD_MS (1.1x os 50ms nominais) desde o boot; só HIL.
    'controller_deadline_miss_count',
    'cpu_percent_mean', 'cpu_percent_std', 'cpu_percent_peak',
    'memory_metric_mean', 'memory_metric_std', 'memory_metric_peak',
    'resource_sample_count',
    # heap_free_bytes_*: heap do FreeRTOS via xPortGetFreeHeapSize()/...Minimum...;
    # só em HIL, comparar com configTOTAL_HEAP_SIZE. Vazio em SIL (heap do SO).
    'heap_free_bytes_current', 'heap_free_bytes_min',
    # heap_free_bytes_*_microros: heap separado do micro-ROS/rclc/XRCE-DDS, isola a
    # pressão de memória da comunicação da das tasks da aplicação. Só em HIL.
    'heap_free_bytes_current_microros', 'heap_free_bytes_min_microros',
    # microros_session_drop_count: contador de quantas vezes uma sessão micro-ROS
    # caiu e precisou reconectar; métrica de robustez, só em HIL.
    'microros_session_drop_count',
    # obstacle_response_latency: tempo de resposta do loop percepção-ação, do
    # obstáculo cruzar obstacle_reaction_range_m até o primeiro cmd_vel fora do deadband.
    'obstacle_response_latency_mean_ms', 'obstacle_response_latency_min_ms',
    'obstacle_response_latency_max_ms', 'obstacle_response_latency_sample_count',
]


class EpisodeMonitorNode(Node):
    """Evaluates a single simulation episode (SIL or HIL) and writes the
    result to CSV. Doesn't participate in robot control and doesn't
    print anything to the terminal -- all observable output is in the
    CSV files."""

    def __init__(self):
        super().__init__('episode_monitor_node')

        self.declare_parameter('ground_truth_tf_topic',
                                '/reactive_nav_sim/ground_truth/robot_pose')
        self.declare_parameter('ground_truth_frame', 'a200_0000/robot')
        self.declare_parameter('sensor_frame_topic', '/reactive_nav/sensor_frame')
        self.declare_parameter('cmd_vel_topic', '/a200_0000/cmd_vel')
        self.declare_parameter('resource_usage_topic', '/reactive_nav/resource_usage')
        self.declare_parameter(
            'control_loop_timing_topic', '/reactive_nav/control_loop_timing')
        # resource_usage_stm32_topic: payload combinado publicado pelo firmware
        # (communication_task.c), só em modo hil, em paralelo aos tópicos acima.
        self.declare_parameter(
            'resource_usage_stm32_topic', '/reactive_nav/resource_usage_stm32')

        # comm_rtt_topic: RTT já calculado, publicado por comm_jitter_probe_node.py
        # (ping-pong com o firmware), uma amostra por ping. Só chega em modo hil.
        self.declare_parameter('comm_rtt_topic', '/reactive_nav/comm_rtt_ms')

        self.declare_parameter('goal_world_x', 0.0)
        self.declare_parameter('goal_world_y', 0.0)
        self.declare_parameter('goal_tolerance', 0.5)

        self.declare_parameter('collision_range_m', 0.15)
        self.declare_parameter('stuck_linear_speed_mps', 0.03)
        self.declare_parameter('stuck_timeout_sec', 15.0)
        self.declare_parameter('mission_timeout_sec', 180.0)
        self.declare_parameter('sample_rate_hz', 10.0)

        # sensor_frame/cmd_vel_nominal_hz: frequência de projeto de cada stream,
        # usada só para estimar perda de pacotes (expected = nominal x duração).
        self.declare_parameter('sensor_frame_nominal_hz', 20.0)
        self.declare_parameter('cmd_vel_nominal_hz', 20.0)

        # obstacle_reaction_range_m/angular_deadband_radps: critério de "reação real"
        # (vs. ruído); precisa bater com o raio de influência do campo repulsivo (d0).
        self.declare_parameter('obstacle_reaction_range_m', 5.0)
        self.declare_parameter('angular_deadband_radps', 0.05)

        self.declare_parameter('mode', 'sil')
        self.declare_parameter('world', 'unknown')
        self.declare_parameter('episode_id', '')
        self.declare_parameter(
            'output_dir', os.path.expanduser('~/reactive_nav_episodes'))

        self._ground_truth_frame = self.get_parameter('ground_truth_frame').value
        self._goal_world_x = float(self.get_parameter('goal_world_x').value)
        self._goal_world_y = float(self.get_parameter('goal_world_y').value)
        self._goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self._collision_range_m = float(self.get_parameter('collision_range_m').value)
        self._stuck_speed_threshold = float(
            self.get_parameter('stuck_linear_speed_mps').value)
        self._stuck_timeout_sec = float(self.get_parameter('stuck_timeout_sec').value)
        self._mission_timeout_sec = float(self.get_parameter('mission_timeout_sec').value)
        self._sensor_frame_nominal_hz = float(
            self.get_parameter('sensor_frame_nominal_hz').value)
        self._cmd_vel_nominal_hz = float(self.get_parameter('cmd_vel_nominal_hz').value)
        self._obstacle_reaction_range_m = float(
            self.get_parameter('obstacle_reaction_range_m').value)
        self._angular_deadband_radps = float(
            self.get_parameter('angular_deadband_radps').value)
        self._mode = str(self.get_parameter('mode').value)
        self._world = str(self.get_parameter('world').value)
        self._output_dir = str(self.get_parameter('output_dir').value)

        wall_clock_start = time.time()
        episode_id_param = str(self.get_parameter('episode_id').value)
        self._episode_id = episode_id_param or (
            f'{self._mode}_{self._world}_{int(wall_clock_start)}')

        os.makedirs(self._output_dir, exist_ok=True)
        self._timeseries_path = os.path.join(
            self._output_dir, f'episode_{self._episode_id}_timeseries.csv')
        self._summary_path = os.path.join(self._output_dir, 'episodes_summary.csv')
        self._comm_summary_path = os.path.join(
            self._output_dir, 'episodes_comm_summary.csv')
        # episodes_controller_summary_<mode>.csv: um arquivo separado por modo,
        # pois memory_metric_* tem unidades físicas diferentes entre SIL/HIL.
        self._controller_summary_path = os.path.join(
            self._output_dir, f'episodes_controller_summary_{self._mode}.csv')

        self._timeseries_file = open(self._timeseries_path, 'w', newline='')
        self._timeseries_writer = csv.writer(self._timeseries_file)
        self._timeseries_writer.writerow(TIMESERIES_HEADER)

        # O episódio começa no instante em que este nó sobe (sincronizado
        # com o relógio da simulação via use_sim_time).
        self._t0 = self.get_clock().now()
        self._wall_clock_start = wall_clock_start

        self._robot_world_pose = None  # (x, y)
        self._last_pose_for_path = None
        self._path_length_m = 0.0

        self._spawn_time_rel = None
        self._controller_start_time_rel = None
        # Marco real de início do stream sensor_frame (primeira mensagem recebida),
        # diferente de _spawn_time_rel pois sensor_packer_node sobe depois do spawn.
        self._first_sensor_frame_time_rel = None

        self._min_obstacle_range_m = math.inf
        self._collision_latched = False
        self._collision_time_rel = None

        self._stuck_since = None
        self._stuck_latched = False

        self._last_cmd_vel = (0.0, 0.0)
        self._cmd_vel_sum_linear_abs = 0.0
        self._cmd_vel_sum_angular_abs = 0.0
        self._last_angular_sign = 0
        self._oscillation_count = 0

        # obstacle_response_latency: máquina de 2 estados sobre o cruzamento do raio
        # de reação; trigger e resposta usam o mesmo relógio local (chegada no monitor).
        self._obstacle_in_range = False
        self._awaiting_reaction = False
        self._reaction_trigger_time_rel = None
        self._obstacle_response_latency_samples_sec = deque(maxlen=4000)

        self._sensor_frame_rate = _RateTracker()
        self._cmd_vel_rate = _RateTracker()
        self._last_sensor_frame_stamp = None

        # Amostragem de latência fim-a-fim sensor_frame -> cmd_vel, via timestamps
        # embutidos (header.stamp), nunca pelo horário de chegada no monitor.
        self._e2e_latency_samples_sec = deque(maxlen=4000)
        # header.stamp (s) do último sensor_frame recebido, para parear com o
        # cmd_vel que ele originou (só para e2e_latency).
        self._last_sensor_frame_header_stamp_sec = None

        # Latência OUTBOUND: cmd_vel pronto -> chegada no tópico final, medida pelo
        # relógio de chegada do próprio monitor (assina o mesmo tópico que o robô).
        self._comm_latency_out_clock = (
            Clock(clock_type=ClockType.SYSTEM_TIME) if self._mode == 'hil' else None)
        self._comm_latency_out_samples_sec = deque(maxlen=4000)
        # Amostras de e2e_latency/comm_latency_out descartadas por violar o teto de
        # plausibilidade -- sempre contadas, nunca descartadas silenciosamente.
        self._e2e_latency_implausible_discarded_count = 0
        self._comm_latency_out_implausible_discarded_count = 0

        # Jitter de comunicação via sonda ping-pong dedicada: comm_rtt_ms é publicado
        # por comm_jitter_probe_node.py, com relógio local próprio. Só chega em hil.
        self._comm_rtt_samples_ms = deque(maxlen=4000)

        # Uso de recursos (CPU/memória) publicado por resource_monitor_node,
        # já normalizado no mesmo formato em SIL e HIL.
        self._cpu_percent_samples = deque(maxlen=4000)
        self._memory_metric_samples = deque(maxlen=4000)

        # Timing do loop de controle, preenchido nos dois modos via
        # control_loop_timing: [comm_latency_in_ms, compute_time_us, loop_period_ms].
        self._comm_latency_in_samples_ms = deque(maxlen=4000)
        self._compute_time_samples_us = deque(maxlen=4000)
        self._loop_period_samples_ms = deque(maxlen=4000)
        self._first_control_loop_timing_seen = False

        # Telemetria combinada publicada direto pelo firmware (resource_usage_stm32,
        # só hil); são agregados cumulativos desde o boot, só guardamos a última leitura.
        self._hil_stm32_sample_count = 0
        self._hil_controller_period_mean_ms = math.nan
        self._hil_controller_period_std_ms = math.nan
        self._hil_controller_period_peak_ms = math.nan
        self._hil_controller_period_sample_count = 0
        self._hil_controller_deadline_miss_count = 0
        self._hil_heap_free_bytes_current = math.nan
        self._hil_heap_free_bytes_min = math.nan
        # heap_free_bytes_*_microros: heap separado do micro-ROS, só existe em
        # firmware atual (payload >=18 campos); firmware antigo deixa como NaN.
        self._hil_heap_free_bytes_current_microros = math.nan
        self._hil_heap_free_bytes_min_microros = math.nan
        # microros_session_drop_count: contador cumulativo de quedas de sessão
        # micro-ROS; só existe em firmware com payload >=19 campos.
        self._hil_microros_session_drop_count = math.nan

        # compute_time_* vindo direto do firmware (timing_telemetry.c), agregado
        # cumulativo desde o boot. Firmware antigo (sem esse payload) continua ok.
        self._hil_compute_time_mean_us = math.nan
        self._hil_compute_time_std_us = math.nan
        self._hil_compute_time_peak_us = math.nan
        self._hil_compute_time_sample_count = 0

        # Frame novo vs repetido: 4ª posição opcional de control_loop_timing; conta
        # quantas iterações consumiram sensor_frame novo vs reaproveitado.
        self._frame_new_count = 0
        self._frame_repeated_count = 0

        self._finalized = False
        self._straight_line_distance_m = None

        self.create_subscription(
            TFMessage, self.get_parameter('ground_truth_tf_topic').value,
            self._on_ground_truth, 20)
        self.create_subscription(
            SensorFrame, self.get_parameter('sensor_frame_topic').value,
            self._on_sensor_frame, qos_profile_sensor_data)
        self.create_subscription(
            TwistStamped, self.get_parameter('cmd_vel_topic').value,
            self._on_cmd_vel, 20)
        self.create_subscription(
            Float32MultiArray, self.get_parameter('resource_usage_topic').value,
            self._on_resource_usage, 10)
        self.create_subscription(
            Float32MultiArray, self.get_parameter('control_loop_timing_topic').value,
            self._on_control_loop_timing, 10)
        # Só chega em modo hil (firmware publica direto, sem passar pelo
        # resource_monitor_node) -- ver _on_resource_usage_stm32.
        self.create_subscription(
            Float32MultiArray, self.get_parameter('resource_usage_stm32_topic').value,
            self._on_resource_usage_stm32, 10)
        # Só chega em modo hil (comm_jitter_probe_node.py só faz sentido
        # com firmware real ecoando o ping).
        self.create_subscription(
            Float32, self.get_parameter('comm_rtt_topic').value,
            self._on_comm_rtt, 10)

        sample_rate_hz = float(self.get_parameter('sample_rate_hz').value)
        self.create_timer(1.0 / sample_rate_hz, self._on_sample_tick)

    def _now_rel_sec(self):
        return (self.get_clock().now() - self._t0).nanoseconds * 1e-9

    def _distance_to_goal(self, x, y):
        return math.hypot(self._goal_world_x - x, self._goal_world_y - y)

    def _write_row(self, t_rel, event):
        rx, ry = self._robot_world_pose if self._robot_world_pose else (math.nan, math.nan)
        dist = self._distance_to_goal(rx, ry) if self._robot_world_pose else math.nan
        sensor_age = (
            (self.get_clock().now().nanoseconds * 1e-9 - self._last_sensor_frame_stamp)
            if self._last_sensor_frame_stamp is not None else math.nan)
        self._timeseries_writer.writerow([
            self._episode_id, self._mode, self._world,
            f'{t_rel:.4f}',
            time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(
                self._wall_clock_start + t_rel)),
            event,
            f'{rx:.4f}' if self._robot_world_pose else '',
            f'{ry:.4f}' if self._robot_world_pose else '',
            f'{dist:.4f}' if self._robot_world_pose else '',
            f'{self._path_length_m:.4f}',
            (f'{self._min_obstacle_range_m:.4f}'
             if math.isfinite(self._min_obstacle_range_m) else ''),
            f'{self._last_cmd_vel[0]:.4f}', f'{self._last_cmd_vel[1]:.4f}',
            f'{sensor_age:.4f}' if math.isfinite(sensor_age) else '',
            self._sensor_frame_rate.message_count,
            self._cmd_vel_rate.message_count,
        ])
        self._timeseries_file.flush()

    def _on_ground_truth(self, msg: TFMessage):
        if self._finalized:
            return
        for t in msg.transforms:
            if t.child_frame_id != self._ground_truth_frame:
                continue
            tr = t.transform.translation
            now_rel = self._now_rel_sec()

            if self._spawn_time_rel is None:
                self._spawn_time_rel = now_rel
                self._write_row(now_rel, 'SPAWN_DETECTED')

            if self._last_pose_for_path is not None:
                dx = tr.x - self._last_pose_for_path[0]
                dy = tr.y - self._last_pose_for_path[1]
                self._path_length_m += math.hypot(dx, dy)
            self._last_pose_for_path = (tr.x, tr.y)
            self._robot_world_pose = (tr.x, tr.y)

            if self._straight_line_distance_m is None:
                self._straight_line_distance_m = self._distance_to_goal(tr.x, tr.y)
            return

    def _on_sensor_frame(self, msg: SensorFrame):
        if self._finalized:
            return
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        self._last_sensor_frame_stamp = now_sec
        self._sensor_frame_rate.tick(now_sec)

        # header.stamp embutido por sensor_packer_node.py no instante em que o
        # sensor_frame ficou pronto -- usado só para e2e_latency em _on_cmd_vel.
        self._last_sensor_frame_header_stamp_sec = (
            msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

        # Primeira vez que um sensor_frame é observado -- marca o início
        # do loop de controle, visível na série temporal.
        if self._sensor_frame_rate.message_count == 1:
            self._first_sensor_frame_time_rel = self._now_rel_sec()
            self._write_row(self._now_rel_sec(), 'FIRST_SENSOR_FRAME_RECEIVED')

        if len(msg.data) != SENSOR_FRAME_EXPECTED_SIZE:
            return
        positive_ranges = [v for v in msg.data[:LIDAR_SECTOR_COUNT] if v > 0.0]
        if positive_ranges:
            closest = min(positive_ranges)
            if closest < self._min_obstacle_range_m:
                self._min_obstacle_range_m = closest
            if (not self._collision_latched
                    and closest < self._collision_range_m):
                self._collision_latched = True
                self._collision_time_rel = self._now_rel_sec()
                self._write_row(self._collision_time_rel, 'COLLISION_DETECTED')

            # obstacle_response_latency: detecta entrada/saída do raio de reação,
            # com histerese de 20% na saída para não retrigger por oscilação.
            if (not self._obstacle_in_range
                    and closest < self._obstacle_reaction_range_m):
                self._obstacle_in_range = True
                self._awaiting_reaction = True
                self._reaction_trigger_time_rel = self._now_rel_sec()
            elif (self._obstacle_in_range
                  and closest >= self._obstacle_reaction_range_m * 1.2):
                self._obstacle_in_range = False
                self._awaiting_reaction = False
                self._reaction_trigger_time_rel = None

    def _on_cmd_vel(self, msg: TwistStamped):
        if self._finalized:
            return
        # stm32_cmd_vel_watchdog.py marca com esse sufixo em header.frame_id os
        # cmd_vel zero que injeta por timeout (fail-safe) -- nunca a retransmissão real.
        if msg.header.frame_id.endswith('#watchdog_failsafe'):
            return
        # cmd_vel_rate precisa do mesmo domínio de relógio do cmd_vel final: em hil
        # usa relógio de parede dedicado, pois a placa publica em cadência real.
        if self._comm_latency_out_clock is not None:
            now_sec = self._comm_latency_out_clock.now().nanoseconds * 1e-9
        else:
            now_sec = self.get_clock().now().nanoseconds * 1e-9
        self._cmd_vel_rate.tick(now_sec)

        cmd_vel_header_stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # e2e_latency: sensor_frame publicado -> cmd_vel publicado, pelos
        # respectivos header.stamp -- nunca pelo horário de chegada no monitor.
        if (self._last_sensor_frame_header_stamp_sec is not None
                and cmd_vel_header_stamp_sec > 0.0):
            e2e_sec = cmd_vel_header_stamp_sec - self._last_sensor_frame_header_stamp_sec
            if 0.0 <= e2e_sec <= COMM_LATENCY_PLAUSIBILITY_CEILING_SEC:
                self._e2e_latency_samples_sec.append(e2e_sec)
            elif e2e_sec > COMM_LATENCY_PLAUSIBILITY_CEILING_SEC:
                self._e2e_latency_implausible_discarded_count += 1

        # comm_latency_out: cmd_vel publicado -> chegada no tópico final (horário de
        # chegada do monitor); em hil usa o relógio de parede dedicado.
        arrival_sec = now_sec
        if cmd_vel_header_stamp_sec > 0.0:
            comm_out_sec = arrival_sec - cmd_vel_header_stamp_sec
            if 0.0 <= comm_out_sec <= COMM_LATENCY_PLAUSIBILITY_CEILING_SEC:
                self._comm_latency_out_samples_sec.append(comm_out_sec)
            elif comm_out_sec > COMM_LATENCY_PLAUSIBILITY_CEILING_SEC:
                # Quase certamente rmw_uros_sync_session sincronizou com offset
                # errado -- descartado e contado em vez de poluir a média/desvio.
                self._comm_latency_out_implausible_discarded_count += 1

        now_rel = self._now_rel_sec()
        if self._controller_start_time_rel is None:
            self._controller_start_time_rel = now_rel
            self._write_row(now_rel, 'CONTROLLER_STARTED')

        lin = msg.twist.linear.x
        ang = msg.twist.angular.z
        self._last_cmd_vel = (lin, ang)
        self._cmd_vel_sum_linear_abs += abs(lin)
        self._cmd_vel_sum_angular_abs += abs(ang)

        if abs(ang) > 1e-3:
            sign = 1 if ang > 0.0 else -1
            if self._last_angular_sign != 0 and sign != self._last_angular_sign:
                self._oscillation_count += 1
            self._last_angular_sign = sign

        # obstacle_response_latency: primeira reação angular real (acima do deadband)
        # após entrada armada em _on_sensor_frame; uma amostra por entrada no raio.
        if self._awaiting_reaction and abs(ang) > self._angular_deadband_radps:
            if self._reaction_trigger_time_rel is not None:
                latency_sec = now_rel - self._reaction_trigger_time_rel
                if latency_sec >= 0.0:
                    self._obstacle_response_latency_samples_sec.append(latency_sec)
            self._awaiting_reaction = False

    def _on_resource_usage(self, msg: Float32MultiArray):
        if self._finalized or len(msg.data) < 2:
            return
        self._cpu_percent_samples.append(msg.data[0])
        self._memory_metric_samples.append(msg.data[1])

    def _on_control_loop_timing(self, msg: Float32MultiArray):
        # [comm_latency_in_ms, compute_time_us, loop_period_ms, frame_is_new];
        # o 4º campo é opcional para compatibilidade com firmware antigo.
        if self._finalized or len(msg.data) < 3:
            return

        if not self._first_control_loop_timing_seen:
            self._first_control_loop_timing_seen = True
            # Primeira amostra do timing interno do controlador disponível --
            # daqui em diante o detalhamento de latência abaixo tem dados reais.
            self._write_row(self._now_rel_sec(), 'FIRST_CONTROL_LOOP_TIMING_SAMPLE')

        comm_latency_in_ms, compute_time_us, loop_period_ms = msg.data[0:3]
        if math.isfinite(comm_latency_in_ms):
            self._comm_latency_in_samples_ms.append(comm_latency_in_ms)
        if math.isfinite(compute_time_us):
            self._compute_time_samples_us.append(compute_time_us)
        if math.isfinite(loop_period_ms):
            self._loop_period_samples_ms.append(loop_period_ms)

        if len(msg.data) >= 4:
            frame_is_new = msg.data[3]
            if frame_is_new >= 0.5:
                self._frame_new_count += 1
            else:
                self._frame_repeated_count += 1

    def _on_resource_usage_stm32(self, msg):
        """Só chega em modo hil, publicado pelo firmware (communication_task.c).

        O offset do bloco de timing é inferido de len(msg.data), nunca fixo, para
        suportar firmware antigo e novo sem rejeitar a amostra.
        """
        if self._finalized or len(msg.data) < 12:
            return

        is_first_sample = self._hil_stm32_sample_count == 0
        self._hil_stm32_sample_count += 1

        # resource_field_count: 9 no firmware atual (com heap micro-ROS), 7 no
        # antigo -- decide onde ler [7]/[8] e o offset do bloco de timing.
        resource_field_count = 9 if len(msg.data) >= 18 else 7
        timing_offset = resource_field_count

        cpu_pct_controller_task = msg.data[0]
        stack_min_words_controller_task = msg.data[3]
        heap_free_bytes_current = msg.data[5]
        heap_free_bytes_min = msg.data[6]
        if resource_field_count >= 9:
            heap_free_bytes_current_microros = msg.data[7]
            heap_free_bytes_min_microros = msg.data[8]
        else:
            heap_free_bytes_current_microros = math.nan
            heap_free_bytes_min_microros = math.nan
        controller_period_mean_ms = msg.data[timing_offset + 0]
        controller_period_std_ms = msg.data[timing_offset + 1]
        controller_period_peak_ms = msg.data[timing_offset + 2]
        controller_deadline_miss_count = msg.data[timing_offset + 3]
        controller_period_sample_count = msg.data[timing_offset + 4]

        # cpu_percent_*/memory_metric_* reusam os mesmos deques do sil; "memory"
        # em hil é folga de pilha em KB, não RSS do processo.
        if math.isfinite(cpu_pct_controller_task):
            self._cpu_percent_samples.append(cpu_pct_controller_task)
        if math.isfinite(stack_min_words_controller_task):
            self._memory_metric_samples.append(
                stack_min_words_controller_task * 4.0 / 1024.0)

        self._hil_controller_period_mean_ms = controller_period_mean_ms
        self._hil_controller_period_std_ms = controller_period_std_ms
        self._hil_controller_period_peak_ms = controller_period_peak_ms
        self._hil_controller_period_sample_count = int(round(controller_period_sample_count))
        self._hil_controller_deadline_miss_count = int(round(controller_deadline_miss_count))
        self._hil_heap_free_bytes_current = heap_free_bytes_current
        self._hil_heap_free_bytes_min = heap_free_bytes_min
        self._hil_heap_free_bytes_current_microros = heap_free_bytes_current_microros
        self._hil_heap_free_bytes_min_microros = heap_free_bytes_min_microros

        if len(msg.data) >= timing_offset + 9:
            self._hil_compute_time_mean_us = msg.data[timing_offset + 5]
            self._hil_compute_time_std_us = msg.data[timing_offset + 6]
            self._hil_compute_time_peak_us = msg.data[timing_offset + 7]
            self._hil_compute_time_sample_count = int(round(msg.data[timing_offset + 8]))

        # microros_session_drop_count: campo extra após o bloco de timing --
        # cumulativo desde o boot, mantém só a última leitura.
        if len(msg.data) >= timing_offset + 10:
            self._hil_microros_session_drop_count = int(round(msg.data[timing_offset + 9]))

        if is_first_sample:
            self._write_row(self._now_rel_sec(), 'FIRST_RESOURCE_USAGE_STM32_SAMPLE')

    def _on_comm_rtt(self, msg: Float32):
        """RTT (ms) of a ping-pong, measured and computed entirely by
        comm_jitter_probe_node.py (send and receive on that node's same
        local clock). This node just accumulates the raw sample to
        derive mean/std/peak in _finalize. Samples only arrive in hil
        mode.
        """
        if self._finalized:
            return
        if math.isfinite(msg.data) and msg.data >= 0.0:
            self._comm_rtt_samples_ms.append(msg.data)

    def _on_sample_tick(self):
        if self._finalized:
            return

        now_rel = self._now_rel_sec()
        self._write_row(now_rel, '')

        if self._robot_world_pose is not None:
            rx, ry = self._robot_world_pose
            dist = self._distance_to_goal(rx, ry)

            if dist <= self._goal_tolerance:
                self._finalize('SUCCESS', '', now_rel)
                return

            lin, _ = self._last_cmd_vel
            if abs(lin) < self._stuck_speed_threshold:
                if self._stuck_since is None:
                    self._stuck_since = now_rel
                elif (now_rel - self._stuck_since) >= self._stuck_timeout_sec:
                    self._finalize('FAILURE', 'STUCK', now_rel)
                    return
            else:
                self._stuck_since = None

        if self._collision_latched:
            self._finalize('FAILURE', 'COLLISION', now_rel)
            return

        if now_rel >= self._mission_timeout_sec:
            self._finalize('FAILURE', 'TIMEOUT', now_rel)
            return

    def _finalize(self, outcome, failure_reason, now_rel):
        if self._finalized:
            return
        self._finalized = True
        self._write_row(now_rel, f'EPISODE_END_{outcome}')

        sensor_stats = self._sensor_frame_rate.frequency_stats()
        cmd_vel_stats = self._cmd_vel_rate.frequency_stats()

        e2e_latency_samples_ms = [v * 1000.0 for v in self._e2e_latency_samples_sec]
        e2e_latency_mean_ms, e2e_latency_std_ms = _mean_std(e2e_latency_samples_ms)
        e2e_latency_min_ms = (
            min(e2e_latency_samples_ms) if e2e_latency_samples_ms else math.nan)
        e2e_latency_max_ms = (
            max(e2e_latency_samples_ms) if e2e_latency_samples_ms else math.nan)
        e2e_latency_sample_count = len(e2e_latency_samples_ms)

        comm_latency_in_mean_ms, comm_latency_in_std_ms = _mean_std(
            list(self._comm_latency_in_samples_ms))
        comm_latency_in_peak_ms = (
            max(self._comm_latency_in_samples_ms)
            if self._comm_latency_in_samples_ms else math.nan)
        comm_latency_in_sample_count = len(self._comm_latency_in_samples_ms)

        # compute_time_*: em hil prefere o agregado do firmware; em sil ou hil
        # com firmware antigo, cai para o cálculo via deque.
        if self._hil_compute_time_sample_count > 0:
            compute_time_mean_us = self._hil_compute_time_mean_us
            compute_time_std_us = self._hil_compute_time_std_us
            compute_time_peak_us = self._hil_compute_time_peak_us
            compute_time_sample_count = self._hil_compute_time_sample_count
        else:
            compute_time_mean_us, compute_time_std_us = _mean_std(
                list(self._compute_time_samples_us))
            compute_time_peak_us = (
                max(self._compute_time_samples_us)
                if self._compute_time_samples_us else math.nan)
            compute_time_sample_count = len(self._compute_time_samples_us)

        comm_latency_out_samples_ms = [v * 1000.0 for v in self._comm_latency_out_samples_sec]
        comm_latency_out_mean_ms, comm_latency_out_std_ms = _mean_std(
            comm_latency_out_samples_ms)
        comm_latency_out_peak_ms = (
            max(comm_latency_out_samples_ms) if comm_latency_out_samples_ms else math.nan)
        comm_latency_out_sample_count = len(comm_latency_out_samples_ms)

        cpu_mean, cpu_std = _mean_std(list(self._cpu_percent_samples))
        cpu_peak = max(self._cpu_percent_samples) if self._cpu_percent_samples else math.nan
        mem_mean, mem_std = _mean_std(list(self._memory_metric_samples))
        mem_peak = (
            max(self._memory_metric_samples) if self._memory_metric_samples else math.nan)
        resource_sample_count = len(self._cpu_percent_samples)

        # Jitter do loop de controle: em hil usa o agregado já pronto do firmware;
        # em sil, calcula via deque a partir de control_loop_timing.
        if self._hil_stm32_sample_count > 0:
            loop_period_mean_ms = self._hil_controller_period_mean_ms
            loop_period_jitter_ms = self._hil_controller_period_std_ms
            loop_period_peak_ms = self._hil_controller_period_peak_ms
            controller_loop_period_sample_count = self._hil_controller_period_sample_count
        else:
            loop_period_mean_ms, loop_period_jitter_ms = _mean_std(
                list(self._loop_period_samples_ms))
            loop_period_peak_ms = (
                max(self._loop_period_samples_ms)
                if self._loop_period_samples_ms else math.nan)
            controller_loop_period_sample_count = len(self._loop_period_samples_ms)

        frame_is_new_sample_count = self._frame_new_count + self._frame_repeated_count
        frame_new_ratio = (
            (self._frame_new_count / frame_is_new_sample_count)
            if frame_is_new_sample_count else math.nan)

        straight = self._straight_line_distance_m or 0.0
        path = self._path_length_m
        path_efficiency = (straight / path) if path > 1e-6 else 0.0

        cmd_count = max(self._cmd_vel_rate.message_count, 1)
        avg_linear = self._cmd_vel_sum_linear_abs / cmd_count
        avg_angular = self._cmd_vel_sum_angular_abs / cmd_count

        final_dist = (
            self._distance_to_goal(*self._robot_world_pose)
            if self._robot_world_pose else math.nan)

        time_to_spawn = self._spawn_time_rel if self._spawn_time_rel is not None else math.nan
        time_to_controller = (
            self._controller_start_time_rel
            if self._controller_start_time_rel is not None else math.nan)

        min_clearance = (
            self._min_obstacle_range_m
            if math.isfinite(self._min_obstacle_range_m) else math.nan)

        # Perda de pacotes estimada por stream: expected = frequência nominal x
        # janela ativa, contada a partir do início real do stream (não do boot).
        sensor_frame_active_duration = (
            max(0.0, now_rel - self._first_sensor_frame_time_rel)
            if self._first_sensor_frame_time_rel is not None else 0.0)
        sensor_frame_expected_count = max(
            0, round(self._sensor_frame_nominal_hz * sensor_frame_active_duration))
        sensor_frame_loss_pct = (
            max(0.0, (sensor_frame_expected_count - self._sensor_frame_rate.message_count)
                / sensor_frame_expected_count * 100.0)
            if sensor_frame_expected_count > 0 else math.nan)
        cmd_vel_active_duration = (
            max(0.0, now_rel - self._controller_start_time_rel)
            if self._controller_start_time_rel is not None else 0.0)
        cmd_vel_expected_count = max(
            0, round(self._cmd_vel_nominal_hz * cmd_vel_active_duration))
        cmd_vel_loss_pct = (
            max(0.0, (cmd_vel_expected_count - self._cmd_vel_rate.message_count)
                / cmd_vel_expected_count * 100.0)
            if cmd_vel_expected_count > 0 else math.nan)

        # obstacle_response_latency: tempo de resposta do loop percepção-ação
        # (ver docstring de CONTROLLER_SUMMARY_HEADER).
        obstacle_response_latency_samples_ms = [
            v * 1000.0 for v in self._obstacle_response_latency_samples_sec]
        obstacle_response_latency_mean_ms, _ = _mean_std(
            obstacle_response_latency_samples_ms)
        obstacle_response_latency_min_ms = (
            min(obstacle_response_latency_samples_ms)
            if obstacle_response_latency_samples_ms else math.nan)
        obstacle_response_latency_max_ms = (
            max(obstacle_response_latency_samples_ms)
            if obstacle_response_latency_samples_ms else math.nan)
        obstacle_response_latency_sample_count = len(
            obstacle_response_latency_samples_ms)

        self._summary_path = self._append_dataset_csv(
            self._summary_path, SUMMARY_HEADER, [
                self._episode_id, self._mode, self._world, outcome, failure_reason,
                'true' if self._collision_latched else 'false',
                f'{time_to_spawn:.4f}' if math.isfinite(time_to_spawn) else '',
                f'{time_to_controller:.4f}' if math.isfinite(time_to_controller) else '',
                f'{now_rel:.4f}',
                f'{straight:.4f}', f'{path:.4f}', f'{path_efficiency:.4f}',
                f'{avg_linear:.4f}', f'{avg_angular:.4f}',
                f'{self._goal_tolerance:.4f}',
                f'{final_dist:.4f}' if math.isfinite(final_dist) else '',
            ])

        # comm_rtt: amostras já calculadas pela sonda (comm_jitter_probe_node.py),
        # só agregadas aqui -- vazio/NaN em sil.
        comm_rtt_mean_ms, comm_rtt_std_ms = _mean_std(list(self._comm_rtt_samples_ms))
        comm_rtt_peak_ms = (
            max(self._comm_rtt_samples_ms) if self._comm_rtt_samples_ms else math.nan)
        comm_rtt_sample_count = len(self._comm_rtt_samples_ms)

        self._comm_summary_path = self._append_dataset_csv(
            self._comm_summary_path, COMM_SUMMARY_HEADER, [
                self._episode_id, self._mode, self._world,
                f"{sensor_stats['mean_hz']:.4f}", f"{sensor_stats['std_hz']:.4f}",
                f"{sensor_stats['jitter_ms']:.4f}",
                f"{cmd_vel_stats['mean_hz']:.4f}", f"{cmd_vel_stats['std_hz']:.4f}",
                f"{cmd_vel_stats['jitter_ms']:.4f}",
                f'{comm_rtt_mean_ms:.4f}' if math.isfinite(comm_rtt_mean_ms) else '',
                f'{comm_rtt_std_ms:.4f}' if math.isfinite(comm_rtt_std_ms) else '',
                f'{comm_rtt_peak_ms:.4f}' if math.isfinite(comm_rtt_peak_ms) else '',
                comm_rtt_sample_count,
                self._sensor_frame_rate.message_count, sensor_frame_expected_count,
                f'{sensor_frame_loss_pct:.4f}' if math.isfinite(sensor_frame_loss_pct) else '',
                self._cmd_vel_rate.message_count, cmd_vel_expected_count,
                f'{cmd_vel_loss_pct:.4f}' if math.isfinite(cmd_vel_loss_pct) else '',
                f'{e2e_latency_mean_ms:.4f}' if math.isfinite(e2e_latency_mean_ms) else '',
                f'{e2e_latency_std_ms:.4f}' if math.isfinite(e2e_latency_std_ms) else '',
                f'{e2e_latency_min_ms:.4f}' if math.isfinite(e2e_latency_min_ms) else '',
                f'{e2e_latency_max_ms:.4f}' if math.isfinite(e2e_latency_max_ms) else '',
                e2e_latency_sample_count,
                (f'{comm_latency_in_mean_ms:.4f}'
                 if math.isfinite(comm_latency_in_mean_ms) and comm_latency_in_sample_count
                 else ''),
                (f'{comm_latency_in_std_ms:.4f}'
                 if math.isfinite(comm_latency_in_std_ms) and comm_latency_in_sample_count
                 else ''),
                f'{comm_latency_in_peak_ms:.4f}' if math.isfinite(comm_latency_in_peak_ms) else '',
                comm_latency_in_sample_count,
                (f'{comm_latency_out_mean_ms:.4f}'
                 if math.isfinite(comm_latency_out_mean_ms) and comm_latency_out_sample_count
                 else ''),
                (f'{comm_latency_out_std_ms:.4f}'
                 if math.isfinite(comm_latency_out_std_ms) and comm_latency_out_sample_count
                 else ''),
                f'{comm_latency_out_peak_ms:.4f}' if math.isfinite(comm_latency_out_peak_ms) else '',
                comm_latency_out_sample_count,
                self._frame_new_count, self._frame_repeated_count,
                f'{frame_new_ratio:.4f}' if math.isfinite(frame_new_ratio) else '',
                frame_is_new_sample_count,
                self._e2e_latency_implausible_discarded_count,
                self._comm_latency_out_implausible_discarded_count,
            ])

        self._controller_summary_path = self._append_dataset_csv(
            self._controller_summary_path, CONTROLLER_SUMMARY_HEADER, [
                self._episode_id, self._mode, self._world,
                self._oscillation_count,
                f'{min_clearance:.4f}' if math.isfinite(min_clearance) else '',
                (f'{compute_time_mean_us:.4f}'
                 if math.isfinite(compute_time_mean_us) and compute_time_sample_count else ''),
                (f'{compute_time_std_us:.4f}'
                 if math.isfinite(compute_time_std_us) and compute_time_sample_count else ''),
                f'{compute_time_peak_us:.4f}' if math.isfinite(compute_time_peak_us) else '',
                compute_time_sample_count,
                (f'{loop_period_mean_ms:.4f}' if controller_loop_period_sample_count else ''),
                (f'{loop_period_jitter_ms:.4f}' if controller_loop_period_sample_count else ''),
                f'{loop_period_peak_ms:.4f}' if math.isfinite(loop_period_peak_ms) else '',
                controller_loop_period_sample_count,
                (self._hil_controller_deadline_miss_count
                 if self._hil_stm32_sample_count else ''),
                f'{cpu_mean:.4f}' if math.isfinite(cpu_mean) else '',
                f'{cpu_std:.4f}' if math.isfinite(cpu_std) else '',
                f'{cpu_peak:.4f}' if math.isfinite(cpu_peak) else '',
                f'{mem_mean:.4f}' if math.isfinite(mem_mean) else '',
                f'{mem_std:.4f}' if math.isfinite(mem_std) else '',
                f'{mem_peak:.4f}' if math.isfinite(mem_peak) else '',
                resource_sample_count,
                (f'{self._hil_heap_free_bytes_current:.1f}'
                 if math.isfinite(self._hil_heap_free_bytes_current) else ''),
                (f'{self._hil_heap_free_bytes_min:.1f}'
                 if math.isfinite(self._hil_heap_free_bytes_min) else ''),
                (f'{self._hil_heap_free_bytes_current_microros:.1f}'
                 if math.isfinite(self._hil_heap_free_bytes_current_microros) else ''),
                (f'{self._hil_heap_free_bytes_min_microros:.1f}'
                 if math.isfinite(self._hil_heap_free_bytes_min_microros) else ''),
                (self._hil_microros_session_drop_count
                 if math.isfinite(self._hil_microros_session_drop_count) else ''),
                (f'{obstacle_response_latency_mean_ms:.4f}'
                 if math.isfinite(obstacle_response_latency_mean_ms)
                 and obstacle_response_latency_sample_count else ''),
                (f'{obstacle_response_latency_min_ms:.4f}'
                 if math.isfinite(obstacle_response_latency_min_ms) else ''),
                (f'{obstacle_response_latency_max_ms:.4f}'
                 if math.isfinite(obstacle_response_latency_max_ms) else ''),
                obstacle_response_latency_sample_count,
            ])

        self._timeseries_file.flush()
        self._timeseries_file.close()

    def _append_dataset_csv(self, path, header, row):
        """Anexa `row` a `path`, criando o cabeçalho se o arquivo não existir.
        Se o esquema de colunas mudou, redireciona para um arquivo irmão."""
        if os.path.exists(path):
            with open(path, 'r', newline='') as existing_f:
                existing_header = existing_f.readline().rstrip('\r\n')
            expected_header = ','.join(header)
            if existing_header != expected_header:
                self.get_logger().error(
                    'Existing CSV at %s has a different column schema '
                    'than the current header (likely written before '
                    'this split/column set existed); writing rows to a '
                    'sibling file instead so the original is not '
                    'corrupted with misaligned columns.' % path)
                path = path + '.schema_mismatch.csv'

        write_header = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            writer = csv.writer(f)
            if write_header:
                writer.writerow(header)
            writer.writerow(row)
        return path

    def destroy_node(self):
        if not self._finalized:
            self._finalize('INCOMPLETE', 'NODE_SHUTDOWN', self._now_rel_sec())
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EpisodeMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
