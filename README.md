# Reactive Robot Navigation

Infraestrutura unificada para avaliar, em malha fechada, a navegação reativa
de um robô móvel nas configurações **SIL** (*Software-in-the-Loop*) e **HIL**
(*Hardware-in-the-Loop*), usando como caso de estudo a geração de comandos de
velocidade por **Campos Potenciais Artificiais** (*Artificial Potential
Fields* — APF, Khatib, 1986). Este repositório é o produto técnico do
Trabalho de Conclusão de Curso intitulado **Infraestrutura Unificada para 
Avaliação em SIL e HIL da Navegação Reativa de Robôs Móveis por Campos
Potenciais Artificiais**.

Em SIL, o robô Husky A200 e seu LiDAR 2D são simulados no Gazebo e a 
funcionalidade avaliada (APF + conversão em velocidade de referência) é
executada em um nó ROS 2 no computador. Em HIL, a mesma lógica de cálculo,
escrita em C, é executada no microcontrolador **STM32F411CEU6** sob 
FreeRTOS e se comunica com o ROS 2 via micro-ROS, enquanto o robô continua 
simulado no mesmo ambiente Gazebo. As duas configurações compartilham cenário, 
condições iniciais e interfaces de entrada/saída, o que permite comparar 
diretamente o comportamento funcional, o tempo de execução e a regularidade da 
comunicação entre executar a mesma funcionalidade no computador e em um 
dispositivo embarcado de recursos limitados.

## Problema e objetivo

Comparar SIL e HIL exige mais do que repetir o mesmo cenário duas vezes: a
mesma funcionalidade passa a depender, em HIL, da memória, do escalonamento
de tarefas e do enlace serial do microcontrolador, fatores que não existem
quando tudo roda no computador. O objetivo deste trabalho é oferecer uma
infraestrutura que auxilie na avaliação dessa variável (a plataforma de execução 
do gerador de comandos de velocidade) mantendo comum tudo o que não deveria mudar 
entre as duas execuções: o ambiente simulado, os cenários, a pose inicial, o
pré-processamento das entradas e a lógica de cálculo do APF.

O escopo é descritivo: a infraestrutura permite comparar os resultados sob
condições comuns, mas não demonstra equivalência formal entre SIL e HIL, nem
garantias de tempo real, nem a otimalidade da navegação. Ficam fora do
escopo a estimação de pose, o mapeamento, o planejamento global de caminhos
e os testes com o robô físico.

## Arquitetura: Infraestrutura Unificada SIL/HIL

<p align="center">
<img src="./images/arq_infraestrutura.png" alt="Descrição da imagem" width="400">
</p>

A infraestrutura mantém comuns às duas configurações a simulação do robô e
do LiDAR, o pré-processamento das entradas e as interfaces de comunicação;
apenas a execução do núcleo APF e do conversor força→velocidade migra do
computador (SIL) para o microcontrolador (HIL). Essa separação do módulo
avaliado, isolado por interfaces fixas de entrada e saída, é o que permite
trocar a estratégia de navegação sem alterar o restante da malha.

## Arquitetura: Navegação Reativa Orientada a Objetivos
<p align="center">
<img src="./images/arq_geral.png" alt="Descrição da imagem" width="400">
</p>

**Interfaces de comunicação principais:**

| Tópico | Tipo | Conteúdo |
|---|---|---|
| `/goal_pose` | `geometry_msgs/Pose2D` | Posição global do objetivo |
| `/reactive_nav_sim/ground_truth/robot_pose` | `tf2_msgs/TFMessage` | Pose de referência do robô (Gazebo) |
| `/a200_0000/sensors/lidar2d_0/scan` | `sensor_msgs/LaserScan` | Varredura bruta do LiDAR |
| `/reactive_nav/sensor_frame` | `reactive_nav/SensorFrame` (custom) | Entradas de navegação pré-processadas, 20 Hz |
| `/stm32/cmd_vel` | `geometry_msgs/TwistStamped` | Comandos gerados pelo microcontrolador (HIL) |
| `/a200_0000/cmd_vel` | `geometry_msgs/TwistStamped` | Comandos efetivamente aplicados à base simulada |

A mensagem `SensorFrame` reúne, em um único vetor de 32 `float32`, as 30
menores distâncias válidas do LiDAR agrupadas em setores angulares de 9°
(abrindo os 270° do sensor de -135° a 135°) e as coordenadas relativas
`(x_rel, y_rel)` do objetivo no referencial do robô, a mesma representação
é usada em SIL e HIL, inclusive na biblioteca micro-ROS do firmware. Em SIL
a assinatura usa política *reliable*; em HIL, o cliente micro-ROS assina a
entrada em *best effort* e publica os comandos de velocidade em *reliable*.
O período nominal da malha é de 50 ms (20 Hz), adotado como referência e não
como garantia de regularidade.

No firmware, a comunicação e o cálculo das referências de velocidade são
organizados em duas tarefas FreeRTOS que trocam dados por filas de um
elemento, a tarefa de cálculo sempre consome a leitura mais recente, sem
depender de uma chamada direta às operações de comunicação do micro-ROS. Um
supervisor de comandos roda no computador apenas em HIL, encaminha os
comandos recebidos do microcontrolador à base simulada e publica comandos
nulos quando o intervalo sem novas mensagens ultrapassa o limite
estabelecido, preservando a mesma interface de atuação nas duas
configurações mesmo quando há interrupção no envio de comandos pela placa.

## Estrutura do repositório

```
reactive-robot-navigation/
├── firmware/stm32f411_reactive_nav/   # Projeto STM32CubeIDE (HIL)
│   ├── Core/                          # Código gerado pelo CubeMX/HAL
│   ├── Application/
│   │   ├── apf/                       # apf_core: forças de atração/repulsão (formulação clássica de Khatib)
│   │   │                              # apf_controller: converte a força resultante em (v, w)
│   │   ├── communication/             # Tarefa micro-ROS: assina sensor_frame, publica cmd_vel
│   │   └── telemetry/                 # Telemetria de tempo de execução e uso de recursos da placa
│   ├── micro_ros_stm32cubemx_utils/   # Biblioteca micro-ROS gerada para o STM32
│   └── stm32f411_reactive_nav.hex     # Firmware compilado, pronto para gravar na placa
│
├── ros2_ws/src/                       # Workspace ROS 2 (colcon)
│   ├── reactive_nav/                  # Pacote principal
│   │   ├── apf/                       # Mesma lógica de apf_core/apf_controller, em C, usada pelo controller_node
│   │   ├── msg/SensorFrame.msg        # Mensagem com os setores do LiDAR + vetor do objetivo
│   │   ├── src/controller_node.cpp    # Nó C++ que executa o APF no modo SIL
│   │   ├── scripts/sensor_packer_node.py      # Pré-processamento: monta o SensorFrame
│   │   ├── scripts/stm32_cmd_vel_watchdog.py  # Supervisor de comandos vindos da placa (modo HIL)
│   │   └── config/reactive_nav_params.yaml    # Ganhos do APF, porta serial, frequências
│   │
│   ├── reactive_nav_sim/              # Simulação Gazebo
│   │   ├── worlds/*.sdf               # Cenários de teste (repetibilidade e diversidade geométrica)
│   │   ├── config/husky_a200/         # Configuração do robô Husky A200 (pacotes Clearpath Robotics)
│   │   └── launch/reactive_nav_sim.launch.py  # Sobe mundo + robô + seleção SIL/HIL
│   │
│   └── reactive_nav_monitor/          # Instrumentação e análise
│       ├── episode_monitor_node.py           # Registra os indicadores funcionais de cada episódio
│       ├── ground_truth_validator.py         # Confere a posição real do robô/obstáculos
│       ├── trajectory_visualizer.py / obstacle_zone_visualizer.py  # Visualização no RViz
│       ├── comm_jitter_probe_node.py          # Indicadores temporais de comunicação (HIL)
│       └── analysis/compare_sil_hil.py        # Comparação estatística SIL x HIL
│
├── ros2_ws/clean_environment.sh       # Encerra processos ROS 2/Gazebo pendentes
├── images/                            # Visão geral do projeto, infraestrutura e arquitetura de navegação 
├── videos/                            # Registros da bancada de testes com o hardware real
└── LICENSE                            # MIT
```

## Protocolo experimental e resultados

Foram executados 63 episódios: 42 (21 em SIL e 21 em HIL) para a comparação
funcional, computacional e temporal, e mais 21 exclusivamente em HIL para
examinar a continuidade da sessão micro-ROS. Cada episódio é classificado
pelo monitor como **sucesso** (entrada na região de chegada, raio 0,60 m),
**estagnação** (comando linear de baixo módulo sustentado, sem colisão) ou
**aproximação crítica**.

- **Funcional** — nos ensaios de repetibilidade (10 execuções por
  configuração, mesmo cenário), SIL e HIL tiveram sucesso nas dez repetições,
  com percurso médio de 22,501 m (SIL) e 22,580 m (HIL). Nos ensaios de
  diversidade geométrica (11 cenários distintos), ambas as configurações
  tiveram sucesso nos mesmos 8 cenários e estagnação nos mesmos 3. Apesar da
  coincidência dos desfechos, as trajetórias, as menores distâncias medidas
  pelo LiDAR e o número de inversões do comando angular diferiram entre SIL
  e HIL.
- **Computacional** — o tempo médio de execução da rotina de geração de
  comandos foi de 6,50 µs em SIL e 146,11 µs em HIL (0,29% do período
  nominal de 50 ms). O firmware operou com 12.080 bytes livres no heap do
  FreeRTOS durante os ensaios, com ocupação estática de RAM de 83,37% mesmo
  em build *Release*, um indicador de margem reduzida para expandir a
  aplicação embarcada.
- **Temporal** — o período médio do laço de controle foi de 53,41 ms em SIL
  e 73,07 ms em HIL; a frequência média de recepção de comandos caiu de
  19,95 Hz (SIL) para 17,28 Hz (HIL). Em um episódio complementar em HIL,
  uma queda de sessão micro-ROS interrompeu o fluxo de comandos por cerca de
  28,2 s antes da retomada — evento não evidenciado pelo RTT médio nem pelo
  desfecho de sucesso do episódio, o que reforça a necessidade de analisar
  os indicadores em conjunto, e não isoladamente.

### Limitações e continuidade

A comparação está restrita a cenários estáticos e a uma única repetição por
cenário de diversidade geométrica; a pose do robô vem do simulador, sem
incerteza de estimação; e as configurações SIL/HIL ainda diferem em
políticas de comunicação e tratamento de entradas desatualizadas, o que
impede atribuir isoladamente as diferenças observadas à troca de plataforma.
Limitações e lista dos próximos passos: uniformizar os mecanismos de integração 
entre SIL e HIL, ampliar a instrumentação por ciclo, investigar outras resoluções 
do LiDAR, e reutilizar a infraestrutura com outras estratégias de navegação 
(incluindo variações do APF e obstáculos dinâmicos).

## Como usar

### Pré-requisitos

- ROS 2 com Gazebo via `ros_gz` / `clearpath_gz` (para simular o Husky A200).
- `micro_ros_agent` instalado (necessário apenas para o modo HIL).
- STM32CubeIDE, se for recompilar o firmware (o `.hex` já compilado está
  disponível em `firmware/stm32f411_reactive_nav/`).

### Compilar o workspace ROS 2

```bash
cd ros2_ws
colcon build
source install/setup.bash
```

### Rodar em simulação (SIL)

```bash
ros2 launch reactive_nav_sim reactive_nav_sim.launch.py mode:=sil world:=static_corridor 
```

Troque `world:=` por qualquer um dos cenários disponíveis em
`ros2_ws/src/reactive_nav_sim/worlds/` (por exemplo `static_wall_left`,
`static_cylinder_left`, `static_local_min_u`, `static_gnron`,
`none_obstacles`). Os ganhos do APF podem ser ajustados em tempo de
lançamento, sem reflashar nada:

```bash
ros2 launch reactive_nav_sim reactive_nav_sim.launch.py mode:=sil world:=static_corridor k_att:=1.5 k_rep:=10.0 d0:=5.0
```

### Rodar com a placa real (HIL)

1. Grave `firmware/stm32f411_reactive_nav/stm32f411_reactive_nav.hex` na
   placa STM32F411 (ou recompile o projeto no STM32CubeIDE).
2. Conecte a placa por USB/serial e suba o mesmo launch indicando o modo
   `hil` e a porta serial:

```bash
ros2 launch reactive_nav_sim reactive_nav_sim.launch.py mode:=hil world:=static_corridor serial_device:=/dev/ttyUSB0
```

Nesse modo o `micro_ros_agent` é levantado automaticamente, o supervisor de
comandos é ativado no computador, e a placa passa a calcular o `cmd_vel`
sozinha; os ganhos do APF só podem ser alterados reflashando o firmware
(fixados em `firmware/.../Application/apf/apf_controller.h`).

### Acompanhar e gravar um episódio

Gravação dos indicadores de cada episódio em CSV (diretório padrão `~/reactive_nav_episodes`).

Recomenda-se executar via chamada `enable_monitor:=true` no comando de subida da simulação:

```bash
ros2 launch reactive_nav_sim reactive_nav_sim.launch.py mode:=sil world:=static_corridor enable_monitor:=true
```
Mas a outra forma é usando próprio launch do pacote de monitoramento: 

```bash
ros2 launch reactive_nav_monitor reactive_nav_monitor.launch.py mode:=sil world:=static_corridor
```

### Encerrar tudo

```bash
./ros2_ws/clean_environment.sh
```

## Licença

MIT — ver [LICENSE](LICENSE).