# DauerNav

Pilha de navegacao autonoma para veiculo movel com cinematica **Ackermann** (maquina agricola /
veiculo off-road leve) em **ROS 2 Jazzy + Gazebo Harmonic + Nav2 + C++20**, projetada para rodar
100% em CPU + RAM (sem dependencia de GPU NVIDIA) e integrar com o **DauerCollect** pela fronteira
real de barramento veicular (**SocketCAN / J1939**).

## Filosofia: Regra 80 / 20

- **80% stack padrao de mercado:** ROS 2 Jazzy, Gazebo Harmonic, `ros2_control`,
  `robot_localization` (EKF), `slam_toolbox`, `Nav2`, `BehaviorTree.CPP`, Foxglove / PlotJuggler e
  Docker reproduzivel.
- **20% engenharia profunda em C++:** nucleo matematico puro sem dependencia de ROS (`dauernav_core`),
  instrumentacao de falhas/ruido para estudo de cada etapa, plugins C++ proprios dentro do Nav2
  (controlador/recuperacao) e ponte ROS 2 -> SocketCAN (J1939) para o `DauerCollect`.

## Estado Atual

**M0 (Fundacao e CI Local):**
- Arquitetura, ADRs e roteiro M0..M5 documentados em [`docs/`](docs/).
- Imagem Docker multi-estagio (`ci` enxuto + `dev` com Gazebo Harmonic, Nav2, SLAM, EKF, Foxglove e
  suporte a GPU AMD via `/dev/dri`).
- Pacote C++20 puro `dauernav_core` (cinematica de bicicleta Ackermann, `SE(2)`, integrador de
  odometria deterministico e limites fisicos) sem nenhuma dependencia de ROS 2.
- Pacote ROS 2 `dauernav_vehicle` (Lifecycle Node em `rclcpp_lifecycle` acoplado ao `dauernav_core`).
- CI local reproduzivel (`ci/run-local.sh`) com portoes estaticos (`clang-format`, `clang-tidy` com
  `WarningsAsErrors`, regra de camadas `layers.py`, `shellcheck`), build/testes `colcon` e
  sanitizers (`ASan` + `UBSan`).

## Documentacao

| Documento | Conteudo |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Camadas, fluxo de dados, fronteira com `DauerCollect`, invariantes e observabilidade |
| [docs/ROADMAP.md](docs/ROADMAP.md) | Roteiro incremental M0..M5 com criterios de pronto mensuraveis |
| [docs/adr/ADR-0001-repositorio-e-fronteira-can.md](docs/adr/ADR-0001-repositorio-e-fronteira-can.md) | Separacao de repositorio e integracao por `vcan0` (J1939) |
| [docs/adr/ADR-0002-cinematica-ackermann-e-nucleo-puro.md](docs/adr/ADR-0002-cinematica-ackermann-e-nucleo-puro.md) | Modelo Ackermann e isolamento do nucleo `dauernav_core` |
| [docs/adr/ADR-0003-stack-ros2-jazzy-gazebo-harmonic-docker.md](docs/adr/ADR-0003-stack-ros2-jazzy-gazebo-harmonic-docker.md) | Escolha de ROS 2 Jazzy, Gazebo Harmonic, C++20 e Docker multi-estagio |

## Uso Rapido

### Rodar a CI local (mesma imagem do GitHub Actions)

```bash
./ci/run-local.sh quick         # static + build-test
./ci/run-local.sh pr            # static + build-test + asan
./ci/run-local.sh static        # apenas formatacao, clang-tidy, camadas e shellcheck
./ci/run-local.sh asan          # testes do nucleo sob AddressSanitizer + UBSan
```

### Entrar no ambiente de desenvolvimento interativo (Gazebo / RViz2 / Foxglove)

```bash
./docker/dev.sh                 # constroi target `dev` se necessario e abre shell interativo
```

Dentro do container `dev`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon test --event-handlers console_cohesion+
colcon test-result --verbose
```

## Estrutura do Repositorio

```text
.
├── ci/                         CI local (mesmo ponto de entrada do GitHub Actions)
│   ├── checks/layers.py        Regra de camadas (dauernav_core livre de ROS/Gazebo)
│   ├── jobs/                   Scripts individuais dos jobs (static, build-test, asan)
│   └── run-local.sh            Orquestrador local em Docker
├── docker/
│   ├── Dockerfile              Multi-estagio: target `ci` (enxuto) e target `dev` (completo)
│   └── dev.sh                  Launcher de desenvolvimento com suporte a GUI e /dev/dri
├── docs/
│   ├── ARCHITECTURE.md
│   ├── ROADMAP.md
│   └── adr/
└── src/
    ├── dauernav_core/          Biblioteca C++20 pura (sem ROS 2): cinematica Ackermann + SE(2)
    └── dauernav_vehicle/       Pacote ROS 2 (ament_cmake): no lifecycle conectado ao core
```
