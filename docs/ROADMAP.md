# Roteiro de Desenvolvimento (M0 a M5)

Cada marco entrega um sistema executavel, testavel e mensuravel antes de avancar para o proximo.
Pastas e pacotes nascem apenas no marco em que entram em uso.

## M0 — Fundacao, Arquitetura e CI Local *(atual)*
**Objetivo:** Ambiente reproduzivel, nucleo C++20 puro desacoplado de ROS, primeiro no ROS 2
lifecycle e portoes de qualidade passando na CI local.

**Entregaveis:**
- Documentacao de arquitetura, roteiro e ADRs iniciais (`ADR-0001`..`ADR-0003`).
- `docker/Dockerfile` multi-estagio (`ci` enxuto + `dev` completo com Gazebo Harmonic e Nav2).
- `dauernav_core`: tipos `SE(2)`, modelo cinematico Ackermann, geometria de estercamento esquerdo/direito,
  integrador de odometria (Euler e Runge-Kutta 2 / ponto medio) e limites fisicos.
- `dauernav_vehicle`: pacote ROS 2 `ament_cmake` com Lifecycle Node conectando `cmd_vel` ao
  `dauernav_core` e publicando odometria/estado de telemetria.
- `ci/run-local.sh` com jobs `static`, `build-test` e `asan`, alem de `.github/workflows/ci.yml`.

**Criterio de pronto:** `./ci/run-local.sh pr` verde de ponta a ponta.

---

## M1 — Veiculo Ackermann no Gazebo Harmonic + Observabilidade
**Objetivo:** Ver o veiculo real simulado respondendo a comandos, com sensores ruidosos e
inspecao visual em tempo real.

**Entregaveis:**
- Pacote `dauernav_description` (URDF/Xacro de veiculo Ackermann com inercia coerente e sensores:
  LiDAR 2D, IMU, odometria de rodas).
- Pacote `dauernav_bringup` com mundo Gazebo Harmonic (terreno/galpao com corredores e obstaculos)
  e `ros2_control` (`ackermann_steering_controller`).
- Ponte `foxglove_bridge` + layout salvo no Foxglove Studio e PlotJuggler mostrando *ground truth*
  vs. odometria bruta (evidenciando deriva com escorregamento).

**Criterio de pronto:** Teleoperacao fluida no Gazebo; gravacao `.mcap` reproduzivel; erro de
odometria bruta vs. *ground truth* medido.

---

## M2 — Estimacao de Estado (EKF) e SLAM
**Objetivo:** Dominar incerteza, fusao sensorial e mapeamento/localizacao com sensores ruidosos.

**Entregaveis:**
- Integracao do `robot_localization` (EKF fundindo odometria + IMU) e `slam_toolbox` (mapeamento e
  modo localizacao).
- Injetor de falhas de sensor (bias de giroscopio, perda temporaria de odometria, ruido no LiDAR).
- **Modulo profundo (20%):** implementacao de um EKF 2D enxuto no `dauernav_core` (sem ROS)
  comparado quantitativamente (RMSE de posicao e orientacao) contra o `robot_localization` usando
  o mesmo `.mcap`.

**Criterio de pronto:** Mapa consistente com fechamento de loop e relatorio comparativo de RMSE
(odometria bruta vs. EKF proprio vs. `robot_localization`).

---

## M3 — Navegacao Autonoma Ackermann com Nav2 + Behavior Trees
**Objetivo:** Dominar a pilha industrial de navegacao para veiculos nao-holonomicos.

**Entregaveis:**
- Configuracao completa do **Nav2** para Ackermann: **Smac Planner Hybrid-A\*** (respeitando raio
  minimo de giro), costmaps local/global, controlador **Regulated Pure Pursuit** e **MPPI**.
- Orquestracao de missoes com **BehaviorTree.CPP** (patrulha de waypoints, recuperacao com manobra
  de re quando encurralado, parada segura em anomalia).
- Bateria de cenarios de estresse headless (obstaculos surgindo no caminho, corredor estreito).

**Criterio de pronto:** Taxa de sucesso >= 90% em bateria automatizada de cenarios de navegacao
Ackermann, com metricas gravadas.

---

## M4 — Plugin C++ Proprio no Nav2 (Especializacao Profunda)
**Objetivo:** Sair do papel de configurador e comprovar dominio de engenharia estendendo o Nav2
em C++.

**Entregaveis:**
- Escrever um **plugin C++ real do Nav2** (`nav2_core::Controller`) implementado sobre o
  `dauernav_core` — por exemplo, um controlador **Pure Pursuit com limitacao de curvatura/velocidade
  lateral** ou um **MPC linearizado/amostrado** para Ackermann.
- Benchmark automatizado comparando o plugin proprio contra o controlador padrao do Nav2 em erro
  lateral (cross-track error), suavidade de estercamento e tempo de computacao por ciclo.

**Criterio de pronto:** Plugin carregado dinamicamente pelo `controller_server` do Nav2, coberto
por testes unitarios/integracao e benchmark documentado.

---

## M5 — Integracao Ponta a Ponta com o DauerCollect (SocketCAN / J1939)
**Objetivo:** Fechar o ecossistema completo de maquina autonoma de campo.

**Entregaveis:**
- Pacote `dauernav_can_bridge` traduzindo estado de navegacao/veiculo (velocidade, angulo de
  direcao, estado da missao, codigos de falha) para quadros **CAN 29-bit / J1939** em `vcan0`.
- Demonstracao integrada rodando `DauerNav` + `DauerCollect` + broker MQTT em paralelo, provando
  que quedas de broker ou `SIGKILL` no coletor nao interferem na navegacao e nao perdem telemetria.

**Criterio de pronto:** Teste ponta a ponta reproduzivel documentado com video/captura Foxglove +
telemetria MQTT conferida.
