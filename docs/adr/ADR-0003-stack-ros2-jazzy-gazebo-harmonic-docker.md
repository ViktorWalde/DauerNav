# ADR-0003 — Stack ROS 2 Jazzy, Gazebo Harmonic, C++20 e Docker Multi-Estagio

- **Status:** Aceita
- **Data:** 2026-12-29

## Contexto

O host de desenvolvimento roda CachyOS (baseado em Arch Linux), onde pacotes oficiais de ROS 2 nao
tem suporte de primeira classe e atualizacoes rolling quebram ABI de bibliotecas de simulacao.
A maquina possui CPU AMD Ryzen 7 (16 threads), 24 GB de RAM e GPU integrada AMD Radeon 680M (sem
CUDA/NVIDIA).

## Decisao

1. Adotar **ROS 2 Jazzy Jalisco** (LTS ate 2029) sobre **Ubuntu 24.04** e **Gazebo Harmonic**,
   empacotados em **Docker multi-estagio** (`docker/Dockerfile`):
   - **Target `ci`:** enxuto (`ros:jazzy-ros-base` + ferramentas de build, `clang-format`,
     `clang-tidy`, `cppcheck`, `shellcheck`, GTest), usado tanto localmente (`ci/run-local.sh`)
     quanto no GitHub Actions.
   - **Target `dev`:** herda `ci` e adiciona Gazebo Harmonic, Nav2, `slam_toolbox`,
     `robot_localization`, `ros2_control`, RViz2, Foxglove Bridge, PlotJuggler e drivers Mesa/Vulkan
     para aceleracao via `/dev/dri` na Radeon 680M.
2. Padronizar o codigo em **C++20** (totalmente suportado pelo GCC 13 do Ubuntu 24.04 e pelos
   headers de ROS 2 Jazzy / Nav2 sem atritos de compatibilidade).

## Consequencias

- **Positivas:** zero poluicao no host CachyOS; paridade total entre maquina local e GitHub
  Actions; imagem de CI rapida sem baixar Gazebo/RViz2 a cada execucao.
- **Trade-offs:** exige Docker no host e passagem de socket X11/Wayland + `/dev/dri` para janelas
  graficas no ambiente `dev` (automatizado em `docker/dev.sh`).
