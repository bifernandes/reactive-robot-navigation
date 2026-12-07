#!/usr/bin/env python3
"""Compara SIL vs. HIL offline a partir dos quatro CSVs por episódio gerados ->INCOMPLETO
"""
import argparse
import ast
import math
import csv
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

try:
    from scipy.stats import mannwhitneyu
    _HAVE_SCIPY = True
except ImportError:
    _HAVE_SCIPY = False

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


# Cópias estáticas usadas só se a leitura dinâmica (_load_expected_headers)
# falhar; mantidas em sincronia manual com os *_HEADER de episode_monitor_node.py.
_FALLBACK_SUMMARY_HEADER = [
    'episode_id', 'mode', 'world', 'outcome', 'failure_reason',
    'collision_occurred',
    'time_to_spawn_sec', 'time_to_controller_start_sec',
    'mission_duration_sec', 'straight_line_distance_m', 'path_length_m',
    'path_efficiency', 'avg_linear_vel_mps', 'avg_angular_vel_radps',
    'goal_tolerance_m', 'final_distance_to_goal_m',
]

_FALLBACK_COMM_SUMMARY_HEADER = [
    'episode_id', 'mode', 'world',
    'sensor_frame_freq_mean_hz', 'sensor_frame_freq_std_hz',
    'sensor_frame_jitter_ms', 'cmd_vel_freq_mean_hz', 'cmd_vel_freq_std_hz',
    'cmd_vel_jitter_ms',
    'sensor_frame_count', 'sensor_frame_expected_count', 'sensor_frame_loss_pct',
    'cmd_vel_count', 'cmd_vel_expected_count', 'cmd_vel_loss_pct',
    'e2e_latency_mean_ms', 'e2e_latency_std_ms', 'e2e_latency_min_ms',
    'e2e_latency_max_ms', 'e2e_latency_sample_count',
    'comm_latency_in_mean_ms', 'comm_latency_in_std_ms',
    'comm_latency_in_peak_ms', 'comm_latency_in_sample_count',
    'comm_latency_out_mean_ms', 'comm_latency_out_std_ms',
    'comm_latency_out_peak_ms', 'comm_latency_out_sample_count',
    'frame_new_count', 'frame_repeated_count', 'frame_new_ratio',
    'frame_is_new_sample_count',
]

_FALLBACK_CONTROLLER_SUMMARY_HEADER = [
    'episode_id', 'mode', 'world',
    'oscillation_count', 'min_obstacle_clearance_m',
    'compute_time_mean_us', 'compute_time_std_us', 'compute_time_peak_us',
    'compute_time_sample_count',
    'controller_loop_period_mean_ms', 'controller_loop_period_jitter_ms',
    'controller_loop_period_peak_ms', 'controller_loop_period_sample_count',
    'cpu_percent_mean', 'cpu_percent_std', 'cpu_percent_peak',
    'memory_metric_mean', 'memory_metric_std', 'memory_metric_peak',
    'resource_sample_count',
    'obstacle_response_latency_mean_ms', 'obstacle_response_latency_min_ms',
    'obstacle_response_latency_max_ms', 'obstacle_response_latency_sample_count',
]

_CSV_BASENAMES = {
    'summary': 'episodes_summary.csv',
    'comm': 'episodes_comm_summary.csv',
    'controller_sil': 'episodes_controller_summary_sil.csv',
    'controller_hil': 'episodes_controller_summary_hil.csv',
}

_FALLBACK_HEADERS = {
    'summary': _FALLBACK_SUMMARY_HEADER,
    'comm': _FALLBACK_COMM_SUMMARY_HEADER,
    'controller_sil': _FALLBACK_CONTROLLER_SUMMARY_HEADER,
    'controller_hil': _FALLBACK_CONTROLLER_SUMMARY_HEADER,
}

_HEADER_CONST_NAMES = {
    'summary': 'SUMMARY_HEADER',
    'comm': 'COMM_SUMMARY_HEADER',
    # Os dois arquivos físicos (um por modo) compartilham a MESMA constante
    # de cabeçalho -- ver CONTROLLER_SUMMARY_HEADER em episode_monitor_node.py.
    'controller_sil': 'CONTROLLER_SUMMARY_HEADER',
    'controller_hil': 'CONTROLLER_SUMMARY_HEADER',
}

# Métricas diretamente comparáveis entre SIL e HIL (ARQPROJ.md, Seção 2.3).
# e2e_latency/comm_latency_in/compute_time/comm_latency_out isolam cada etapa
# do caminho, a partir dos timestamps embutidos nas próprias mensagens.
COMPARABLE_METRIC_COLUMNS = [
    'mission_duration_sec', 'path_efficiency', 'avg_linear_vel_mps',
    'avg_angular_vel_radps', 'oscillation_count', 'min_obstacle_clearance_m',
    'final_distance_to_goal_m',
    'sensor_frame_freq_mean_hz', 'sensor_frame_freq_std_hz',
    'sensor_frame_jitter_ms', 'cmd_vel_freq_mean_hz', 'cmd_vel_freq_std_hz',
    'cmd_vel_jitter_ms',
    'e2e_latency_mean_ms', 'e2e_latency_std_ms',
    'e2e_latency_min_ms', 'e2e_latency_max_ms',
    'comm_latency_in_mean_ms', 'comm_latency_in_std_ms',
    'comm_latency_in_peak_ms',
    'compute_time_mean_us', 'compute_time_std_us', 'compute_time_peak_us',
    'comm_latency_out_mean_ms', 'comm_latency_out_std_ms',
    'comm_latency_out_peak_ms',
    'controller_loop_period_mean_ms', 'controller_loop_period_jitter_ms',
    'controller_loop_period_peak_ms',
    'cpu_percent_mean', 'cpu_percent_std', 'cpu_percent_peak',
    # frame_new_ratio = fração de ciclos que consumiu sensor_frame novo;
    # *_loss_pct = perda de pacotes estimada por stream (não é detecção real).
    'frame_new_ratio', 'sensor_frame_loss_pct', 'cmd_vel_loss_pct',
    # obstacle_response_latency_mean_ms: tempo de resposta do loop
    # percepção-ação -- métrica central para comparar reatividade SIL vs HIL.
    'obstacle_response_latency_mean_ms',
]

# Memória: mesma coluna de CSV, unidade física diferente por modo (RSS em
# MB no SIL; folga de pilha em KB no HIL). Nunca comparar lado a lado.
MEMORY_COLUMNS = ['memory_metric_mean', 'memory_metric_std', 'memory_metric_peak']
MEMORY_UNIT_BY_MODE = {'sil': 'MB RSS do processo', 'hil': 'KB de folga de pilha'}

# Estimativa INDIRETA (subtração hil-sil) do custo da ponte ROS2<->micro-ROS.
# Não é medição direta: assume que o custo de DDS em HIL é próximo do medido em SIL.
BRIDGE_OVERHEAD_ESTIMATE_COLUMNS = [
    'comm_latency_in_mean_ms',
    'comm_latency_out_mean_ms',
]

# Não há mais coluna exclusiva de HIL nesta versão do esquema; a única
# diferença restante é a unidade da coluna de memória (MEMORY_UNIT_BY_MODE).

MIN_EPISODES_FOR_TEST = 2


def _load_expected_headers():
    """Lê os 3 cabeçalhos dinamicamente de episode_monitor_node.py, para
    nunca divergir do esquema real. Cai na cópia estática se faltar."""
    headers = dict(_FALLBACK_HEADERS)
    try:
        script_dir = Path(__file__).resolve().parent
        node_path = script_dir / '..' / 'reactive_nav_monitor' / 'episode_monitor_node.py'
        if not node_path.exists():
            return headers
        tree = ast.parse(node_path.read_text())
        for node in tree.body:
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    if not isinstance(target, ast.Name):
                        continue
                    for key, const_name in _HEADER_CONST_NAMES.items():
                        if target.id == const_name:
                            try:
                                headers[key] = list(ast.literal_eval(node.value))
                            except Exception:
                                pass
    except Exception:
        pass
    return headers


def find_episode_dirs(paths):
    """Finds directories that contain at least 'episodes_summary.csv'
    (key file, always written -- comm/controller are loaded if present
    in the same directory, see load_dataset). Scans directories
    recursively; files passed directly use their parent directory.
    `*.schema_mismatch.csv` files (any of the 3 basenames, written by
    episode_monitor_node when it finds an incompatible old header) are
    deliberately ignored and reported as a warning -- never mixed into
    valid data."""
    found_dirs = set()
    for p in paths:
        path_obj = Path(p)
        if not path_obj.exists():
            print(
                "aviso: caminho nao encontrado, ignorando: {}".format(p),
                file=sys.stderr,
            )
            continue
        if path_obj.is_file():
            name = path_obj.name
            if name in _CSV_BASENAMES.values():
                found_dirs.add(path_obj.resolve().parent)
            elif name.endswith('.schema_mismatch.csv'):
                print(
                    "aviso: ignorando arquivo de schema divergente: {}".format(p),
                    file=sys.stderr,
                )
            else:
                continue
        elif path_obj.is_dir():
            for mismatch in path_obj.rglob('*.schema_mismatch.csv'):
                print(
                    "aviso: ignorando arquivo de schema divergente: {}".format(mismatch),
                    file=sys.stderr,
                )
            for match in path_obj.rglob(_CSV_BASENAMES['summary']):
                found_dirs.add(match.resolve().parent)

    return sorted(found_dirs)


def _load_csv_as_dicts(path, expected_header):
    """Le um CSV e valida seu cabecalho contra `expected_header`. Aborta
    o programa inteiro (sys.exit(1)) se o cabecalho divergir -- misturar
    schemas diferentes na mesma comparacao produziria estatisticas sem
    sentido. Retorna um dict {episode_id: row_dict}; se um episode_id se
    repetir no arquivo, a ultima linha prevalece e um aviso e' emitido."""
    with open(path, newline='') as f:
        reader = csv.reader(f)
        try:
            found_header = next(reader)
        except StopIteration:
            found_header = []

    if found_header != expected_header:
        print(
            "ERRO: schema divergente em {}\n"
            "  esperado:  {}\n"
            "  encontrado: {}\n"
            "Isto e' exatamente o tipo de corrupcao silenciosa que o "
            "guard de schema em episode_monitor_node.py existe para "
            "evitar. Corrija o arquivo ou exclua-o da comparacao antes "
            "de prosseguir.".format(path, expected_header, found_header),
            file=sys.stderr,
        )
        sys.exit(1)

    rows_by_episode = {}
    with open(path, newline='') as f:
        dict_reader = csv.DictReader(f, fieldnames=expected_header)
        next(dict_reader)  # pula a linha de cabecalho ja validada acima
        for row in dict_reader:
            row = dict(row)
            episode_id = row.get('episode_id')
            if episode_id in rows_by_episode:
                print(
                    "aviso: episode_id '{}' duplicado em {} -- mantendo a "
                    "ultima linha.".format(episode_id, path),
                    file=sys.stderr,
                )
            rows_by_episode[episode_id] = row

    return rows_by_episode


def load_dataset(episode_dirs, expected_headers):
    """Loads and joins, per episode_id, the four CSVs from each directory in
    `episode_dirs` (episodes_summary.csv required; episodes_comm_summary.csv
    and episodes_controller_summary_sil.csv/_hil.csv loaded if present).
    Returns a flattened list of dicts, one per episode, with all
    columns from the combined sources (episode_id/mode/world not duplicated)."""
    if not episode_dirs:
        print(
            "ERRO: nenhum episodes_summary.csv valido encontrado nos "
            "caminhos informados",
            file=sys.stderr,
        )
        sys.exit(1)

    all_rows = []
    for episode_dir in episode_dirs:
        summary_path = episode_dir / _CSV_BASENAMES['summary']
        if not summary_path.exists():
            continue
        summary_rows = _load_csv_as_dicts(summary_path, expected_headers['summary'])

        comm_path = episode_dir / _CSV_BASENAMES['comm']
        comm_rows = {}
        if comm_path.exists():
            comm_rows = _load_csv_as_dicts(comm_path, expected_headers['comm'])
        else:
            print(
                "aviso: {} ausente em {} -- metricas de comunicacao "
                "ficarao vazias para estes episodios.".format(
                    _CSV_BASENAMES['comm'], episode_dir),
                file=sys.stderr,
            )

        # episodes_controller_summary_sil.csv / _hil.csv: dois arquivos
        # separados por modo, combinados com segurança num único dict.
        controller_rows = {}
        found_any_controller_file = False
        for key in ('controller_sil', 'controller_hil'):
            controller_path = episode_dir / _CSV_BASENAMES[key]
            if controller_path.exists():
                found_any_controller_file = True
                controller_rows.update(
                    _load_csv_as_dicts(controller_path, expected_headers[key]))
        if not found_any_controller_file:
            print(
                "aviso: nem {} nem {} encontrados em {} -- metricas de "
                "desempenho do controlador ficarao vazias para estes "
                "episodios.".format(
                    _CSV_BASENAMES['controller_sil'],
                    _CSV_BASENAMES['controller_hil'], episode_dir),
                file=sys.stderr,
            )

        n_rows = 0
        for episode_id, srow in summary_rows.items():
            merged = dict(srow)
            merged['_source_dir'] = str(episode_dir)

            crow = comm_rows.get(episode_id)
            if crow is None:
                print(
                    "aviso: episode_id '{}' sem linha correspondente em {} "
                    "(diretorio {})".format(
                        episode_id, _CSV_BASENAMES['comm'], episode_dir),
                    file=sys.stderr,
                )
            else:
                merged.update(
                    {k: v for k, v in crow.items() if k not in ('episode_id', 'mode', 'world')})

            ctrow = controller_rows.get(episode_id)
            if ctrow is None:
                print(
                    "aviso: episode_id '{}' sem linha correspondente em "
                    "{}/{} (diretorio {})".format(
                        episode_id, _CSV_BASENAMES['controller_sil'],
                        _CSV_BASENAMES['controller_hil'], episode_dir),
                    file=sys.stderr,
                )
            else:
                merged.update(
                    {k: v for k, v in ctrow.items() if k not in ('episode_id', 'mode', 'world')})

            all_rows.append(merged)
            n_rows += 1

        print("OK: {} ({} episodios)".format(episode_dir, n_rows))

    return all_rows


def _to_float(value):
    try:
        if value is None or value == '':
            return float('nan')
        return float(value)
    except ValueError:
        return float('nan')


def group_rows(rows):
    """Agrupa as linhas por modo e mundo: {mode: {world: [row, ...]}}.

    As chaves 'mode' e 'world' de cada linha ja vem em minusculas de
    episode_monitor_node.py, mas normalizamos com .strip().lower() de
    forma defensiva antes de usa-las como chave de dicionario.
    """
    grouped = defaultdict(lambda: defaultdict(list))
    for row in rows:
        mode = str(row.get('mode', '')).strip().lower()
        world = str(row.get('world', '')).strip().lower()
        grouped[mode][world].append(row)

    return {mode: dict(worlds) for mode, worlds in grouped.items()}


def success_rate(rows):
    """Fracao de episodios com outcome SUCCESS, ou NaN se rows estiver vazio."""
    if not rows:
        return float('nan')

    n_success = sum(
        1 for row in rows if str(row.get('outcome', '')).strip().upper() == 'SUCCESS'
    )
    return n_success / len(rows)


def numeric_stats(rows, column):
    """Estatisticas basicas (n, mean, std, values) de uma coluna numerica.

    Valores invalidos ou ausentes (NaN apos _to_float) sao excluidos antes
    do calculo de media e desvio padrao.
    """
    values = [_to_float(row.get(column)) for row in rows]
    values = [v for v in values if not math.isnan(v)]

    n = len(values)
    if n == 0:
        return {'n': 0, 'mean': float('nan'), 'std': float('nan'), 'values': []}

    arr = np.array(values, dtype=float)
    return {
        'n': n,
        'mean': float(np.mean(arr)),
        'std': float(np.std(arr)),
        'values': values,
    }


def check_equivalent_conditions(grouped):
    """Checks whether SIL and HIL conditions are comparable to each other.

    Returns a list of warnings (strings) without printing anything. Returns
    an empty list if 'sil' or 'hil' is entirely absent from `grouped` --
    this is expected when the user has so far only run one of the sides.
    """
    warnings = []
    if 'sil' not in grouped or 'hil' not in grouped:
        return warnings

    sil_worlds = set(grouped['sil'].keys())
    hil_worlds = set(grouped['hil'].keys())

    if sil_worlds != hil_worlds:
        warnings.append(
            "mundos testados divergem entre SIL ({}) e HIL ({}) -- "
            "comparacoes so fazem sentido dentro do mesmo mundo.".format(
                sorted(sil_worlds), sorted(hil_worlds)
            )
        )

    common_worlds = sil_worlds & hil_worlds
    for world in sorted(common_worlds):
        sil_rows = grouped['sil'][world]
        hil_rows = grouped['hil'][world]

        sil_dist = numeric_stats(sil_rows, 'straight_line_distance_m')
        hil_dist = numeric_stats(hil_rows, 'straight_line_distance_m')
        if not math.isnan(sil_dist['mean']) and not math.isnan(hil_dist['mean']):
            if abs(sil_dist['mean'] - hil_dist['mean']) > 0.5:
                warnings.append(
                    "world '{}': mean straight_line_distance_m diverges between "
                    "SIL ({:.3f} m) and HIL ({:.3f} m) -- used here as a proxy "
                    "for 'same goal position' since goal_world_x/goal_world_y "
                    "are not persisted in episodes_summary.csv; the divergence "
                    "suggests the SIL and HIL episodes were not run with the "
                    "same goal.".format(
                        world, sil_dist['mean'], hil_dist['mean']
                    )
                )

        sil_tol = numeric_stats(sil_rows, 'goal_tolerance_m')
        hil_tol = numeric_stats(hil_rows, 'goal_tolerance_m')
        if not math.isnan(sil_tol['mean']) and not math.isnan(hil_tol['mean']):
            if abs(sil_tol['mean'] - hil_tol['mean']) > 1e-6:
                warnings.append(
                    "mundo '{}': goal_tolerance_m media diverge entre SIL "
                    "({:.6f} m) e HIL ({:.6f} m) -- episodios de SIL e HIL "
                    "usaram parametros goal_tolerance diferentes.".format(
                        world, sil_tol['mean'], hil_tol['mean']
                    )
                )

    return warnings


def compare_metric(sil_rows, hil_rows, column):
    """Compares a metric between SIL and HIL for the same world.

    Returns a dict with each side's stats (via numeric_stats), the
    difference of means (hil - sil) and, when possible, the result of
    the Mann-Whitney U test (two-sided). The test is omitted (None) when
    scipy isn't available, when either side has fewer than
    MIN_EPISODES_FOR_TEST valid values, or when scipy raises an error
    (e.g. all values identical on both sides).
    """
    sil_stats = numeric_stats(sil_rows, column)
    hil_stats = numeric_stats(hil_rows, column)

    if math.isnan(sil_stats['mean']) or math.isnan(hil_stats['mean']):
        mean_diff = float('nan')
    else:
        mean_diff = hil_stats['mean'] - sil_stats['mean']

    test = None
    if (
        _HAVE_SCIPY
        and sil_stats['n'] >= MIN_EPISODES_FOR_TEST
        and hil_stats['n'] >= MIN_EPISODES_FOR_TEST
    ):
        try:
            statistic, pvalue = mannwhitneyu(
                sil_stats['values'], hil_stats['values'], alternative='two-sided'
            )
            test = {'statistic': float(statistic), 'pvalue': float(pvalue)}
        except Exception:
            test = None

    return {
        'column': column,
        'sil': sil_stats,
        'hil': hil_stats,
        'mean_diff': mean_diff,
        'test': test,
    }


def _fmt(value):
    """Formata um valor float com 4 casas decimais, ou 'NaN' se invalido."""
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return 'NaN'
    return '{:.4f}'.format(value)


def print_report(grouped, warnings):
    """Imprime um relatorio textual completo da comparacao SIL vs HIL."""
    print("=== Comparacao SIL vs HIL ===")

    if warnings:
        print()
        print("AVISOS DE CONDICOES EQUIVALENTES:")
        for warning in warnings:
            print("  - {}".format(warning))

    for mode in sorted(grouped.keys()):
        worlds = grouped[mode]
        for world in sorted(worlds.keys()):
            rows = worlds[world]
            print()
            print(
                "[{}/{}] n={} success_rate={:.0%}".format(
                    mode, world, len(rows), success_rate(rows)
                )
            )

            unit = MEMORY_UNIT_BY_MODE.get(mode, 'unidade desconhecida')
            print("  memoria ({}):".format(unit))
            for column in MEMORY_COLUMNS:
                stats = numeric_stats(rows, column)
                print(
                    "    {}: mean={} std={} n={}".format(
                        column, _fmt(stats['mean']), _fmt(stats['std']), stats['n']
                    )
                )

    print()
    print("=== Metricas comparaveis SIL vs HIL (por mundo) ===")

    sil_worlds = grouped.get('sil', {})
    hil_worlds = grouped.get('hil', {})

    if 'sil' not in grouped or 'hil' not in grouped:
        missing_mode = 'sil' if 'sil' not in grouped else 'hil'
        present_mode = 'hil' if missing_mode == 'sil' else 'sil'
        print(
            "Comparacao pendente: ainda nao ha episodios do modo '{}' "
            "para comparar com '{}'.".format(missing_mode, present_mode)
        )
        return

    common_worlds = sorted(set(sil_worlds.keys()) & set(hil_worlds.keys()))
    for world in common_worlds:
        sil_rows = sil_worlds[world]
        hil_rows = hil_worlds[world]
        for column in COMPARABLE_METRIC_COLUMNS:
            result = compare_metric(sil_rows, hil_rows, column)
            line = (
                "  [{}] {}: sil={} (n={}) hil={} (n={}) diff(hil-sil)={}".format(
                    world,
                    column,
                    _fmt(result['sil']['mean']),
                    result['sil']['n'],
                    _fmt(result['hil']['mean']),
                    result['hil']['n'],
                    _fmt(result['mean_diff']),
                )
            )
            if result['test'] is not None:
                line += " mannwhitney p={:.4f}".format(result['test']['pvalue'])
            else:
                line += " [n insuficiente para teste estatistico]"
            print(line)

    print()
    print("=== Estimativa indireta: custo da ponte micro-ROS Agent + UART (HIL) ===")
    print(
        "ESTIMATIVA por subtracao (hil-sil), nao medicao direta: o "
        "micro_ros_agent em uso e' o pacote binario de sistema, sem "
        "timestamps internos que separem 'DDS no PC' de 'ponte + UART'. "
        "Assume-se custo de DDS no HIL proximo ao medido no SIL."
    )
    for world in common_worlds:
        sil_rows = sil_worlds[world]
        hil_rows = hil_worlds[world]
        for column in BRIDGE_OVERHEAD_ESTIMATE_COLUMNS:
            result = compare_metric(sil_rows, hil_rows, column)
            print(
                "  [{}] overhead estimado via {}: {} ms (hil={} sil={}, n_hil={} n_sil={})".format(
                    world, column, _fmt(result['mean_diff']),
                    _fmt(result['hil']['mean']), _fmt(result['sil']['mean']),
                    result['hil']['n'], result['sil']['n'],
                )
            )


def make_plots(grouped, output_dir):
    """Gera graficos matplotlib (boxplots por metrica/mundo e taxa de
    sucesso) e salva como PNG em output_dir (Path ja criado pelo chamador).
    """
    if 'sil' not in grouped or 'hil' not in grouped:
        print(
            "aviso: pulando geracao de graficos -- faltam episodios de um dos "
            "modos (sil ou hil).",
            file=sys.stderr,
        )
        return

    sil_worlds = grouped['sil']
    hil_worlds = grouped['hil']
    common_worlds = sorted(set(sil_worlds.keys()) & set(hil_worlds.keys()))

    for world in common_worlds:
        sil_rows = sil_worlds[world]
        hil_rows = hil_worlds[world]
        for column in COMPARABLE_METRIC_COLUMNS:
            sil_values = numeric_stats(sil_rows, column)['values']
            hil_values = numeric_stats(hil_rows, column)['values']

            if not sil_values or not hil_values:
                print(
                    "aviso: pulando grafico de '{}' no mundo '{}' -- "
                    "valores insuficientes em um dos modos.".format(
                        column, world
                    ),
                    file=sys.stderr,
                )
                continue

            fig, ax = plt.subplots()
            try:
                ax.boxplot(
                    [sil_values, hil_values], tick_labels=['SIL', 'HIL']
                )
            except TypeError:
                ax.boxplot(
                    [sil_values, hil_values], labels=['SIL', 'HIL']
                )
            ax.set_title("{} -- mundo: {}".format(column, world))
            ax.set_ylabel(column)
            fig.savefig(
                output_dir / "{}_{}.png".format(world, column),
                bbox_inches='tight',
            )
            plt.close(fig)

    # Gráfico combinado de taxa de sucesso, incluindo todos os grupos
    # modo/mundo presentes em `grouped`.
    labels = []
    rates = []
    colors = []
    color_by_mode = {'sil': 'tab:blue', 'hil': 'tab:orange'}
    for mode in sorted(grouped.keys()):
        worlds = grouped[mode]
        for world in sorted(worlds.keys()):
            labels.append("{}/{}".format(mode, world))
            rates.append(success_rate(worlds[world]))
            colors.append(color_by_mode.get(mode, 'tab:gray'))

    fig, ax = plt.subplots()
    ax.bar(range(len(labels)), rates, color=colors)
    ax.set_xticks(range(len(labels)))
    ax.set_xticklabels(labels, rotation=45, ha='right')
    ax.set_ylim(0, 1)
    ax.set_ylabel('success_rate')
    ax.set_title("Taxa de sucesso por configuracao")
    fig.savefig(output_dir / "success_rate.png", bbox_inches='tight')
    plt.close(fig)

    print("Graficos salvos em: {}".format(output_dir))


def build_arg_parser():
    """Constroi o parser de argumentos de linha de comando."""
    parser = argparse.ArgumentParser(
        prog='compare_sil_hil.py',
        description=(
            "Comparacao offline SIL vs. HIL a partir dos quatro CSVs por "
            "episodio (episodes_summary.csv, episodes_comm_summary.csv, "
            "episodes_controller_summary_sil.csv, "
            "episodes_controller_summary_hil.csv) gerados por execucoes "
            "manuais (Fase 8 do ARQPROJ.md de reactive_nav_monitor), "
            "unidos por episode_id."
        ),
    )
    parser.add_argument(
        'paths',
        nargs='+',
        help=(
            "arquivos episodes_summary.csv/episodes_comm_summary.csv/"
            "episodes_controller_summary_sil.csv/"
            "episodes_controller_summary_hil.csv ou diretorios para busca "
            "recursiva"
        ),
    )
    parser.add_argument(
        '--output-dir',
        default='./compare_sil_hil_output',
        help=(
            "diretorio de saida para os graficos gerados (padrao: "
            "./compare_sil_hil_output)"
        ),
    )
    return parser


def main(argv=None):
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    expected_headers = _load_expected_headers()
    episode_dirs = find_episode_dirs(args.paths)
    rows = load_dataset(episode_dirs, expected_headers)

    for row in rows:
        row['mode'] = str(row.get('mode', '')).strip().lower()
        row['world'] = str(row.get('world', '')).strip().lower()

    grouped = group_rows(rows)
    warnings = check_equivalent_conditions(grouped)
    print_report(grouped, warnings)

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    make_plots(grouped, output_dir)

    return 0


if __name__ == '__main__':
    sys.exit(main())
