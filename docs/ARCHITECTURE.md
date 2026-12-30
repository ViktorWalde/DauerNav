# Arquitetura do DauerNav

## 1. Visao Geral

O **DauerNav** implementa uma pilha completa de navegacao autonoma para um veiculo com direcao
**Ackermann** em ambiente simulado (Gazebo Harmonic), estruturada como produto irmao independente
do **DauerCollect**.

Principio central: **o nucleo matematico e de controle nao conhece ROS 2 nem Gazebo**. O ROS 2
entra como camada de adaptacao (nos, topicos, TF2, lifecycle, plugins do Nav2) e o `DauerCollect`
entra como processo externo separado, conectado apenas pela fronteira de barramento veicular
(`SocketCAN / vcan0` em J1939).

```mermaid
flowchart LR
    subgraph Sim["Simulacao (Gazebo Harmonic)"]
      Veh["Modelo Ackermann (URDF/Xacro + ros2_control)"]
      Sens["Sensores com ruido: LiDAR 2D, IMU, Odometria/GPS"]
    end

    subgraph ROS["Pilha de Autonomia (ROS 2 Jazzy)"]
      Core["dauernav_core (C++20 puro, sem ROS)"]
      Vehicle["dauernav_vehicle (Lifecycle / Interface)"]
      EKF["Estimação de Estado (robot_localization + comparativo EKF)"]
      SLAM["Mapeamento / Localizacao (slam_toolbox / AMCL)"]
      Nav2["Nav2 (Smac Hybrid-A* + Controlador + BehaviorTree.CPP)"]
      Bridge["dauernav_can_bridge (ROS 2 -> J1939)"]
    end

    subgraph Edge["Produto Irmao (Processo Separado)"]
      Collect["DauerCollect (vcan0 -> Journal -> MQTT)"]
    end

    subgraph Obs["Observabilidade"]
      Fox["Foxglove Studio / RViz2 / PlotJuggler"]
    end

    Veh --> Sens
    Sens --> EKF
    Sens --> SLAM
    Core --> Vehicle
    Core --> Nav2
    EKF --> Nav2
    SLAM --> Nav2
    Nav2 --> Vehicle
    Vehicle --> Veh
    Vehicle --> Bridge
    Bridge -- "vcan0 (CAN/J1939)" --> Collect
    ROS -. "MCAP / Foxglove Bridge" .-> Fox
```

## 2. Regra de Camadas (Verificada na CI)

A separacao de camadas nao e apenas convencao documental: e verificada automaticamente por
`ci/checks/layers.py` em toda execucao da CI.

| Camada | Pacote(s) | Pode depender de | Proibido depender de |
|---|---|---|---|
| **Nucleo puro** | `dauernav_core` | Apenas C++20 stdlib (e, futuramente, Eigen) | `rclcpp`, `nav2_*`, `tf2`, `gz`, `sensor_msgs`, Linux/sockets |
| **Adaptadores ROS 2** | `dauernav_vehicle`, futuros `dauernav_control`, `dauernav_estimation` | `dauernav_core`, ROS 2 (`rclcpp`, `nav2_*`, `tf2`) | Internos do `DauerCollect`, codigo de simulacao grafica |
| **Descricao / Bringup** | Futuros `dauernav_description`, `dauernav_bringup` | URDF/Xacro, YAML, launch, mundos Gazebo | Logica de controle ou estimacao embarcada em launch |
| **Ponte Veicular** | Futuro `dauernav_can_bridge` | `dauernav_core`, ROS 2, SocketCAN (`linux/can.h`) | Headers ou classes internas do `DauerCollect` |

## 3. Invariantes Arquiteturais

1. **Unidades SI e convencao REP-103 / REP-105 em todo lugar:** metros, segundos, radianos,
   frame do robo `base_link` (X frente, Y esquerda, Z cima), arvore de frames
   `map -> odom -> base_link`.
2. **Sem dependencia de relogio de parede na matematica:** todo passo de integracao ou filtragem
   recebe `dt` explicito (ou timestamp deterministico). Testes unitarios nao usam `std::chrono::system_clock::now()`.
3. **Limites fisicos explicitos no dominio:** distancia entre eixos (`wheelbase`), angulo maximo de
   estercamento (`max_steering_angle`), velocidade maxima e taxa de estercamento sao validados na
   construcao dos parametros — nunca assumidos silenciosamente.
4. **Build rigoroso por padrao:** `-Wall -Wextra -Wpedantic -Werror`, `clang-format`, `clang-tidy`
   com `WarningsAsErrors: '*'`, e sanitizers (`ASan` + `UBSan` com `-fno-sanitize-recover=all`) no
   nucleo.
5. **Observabilidade de primeira classe:** cada marco a partir do M1 deve expor metricas
   comparaveis (erro RMS contra *ground truth*, tempo de ciclo, taxa de sucesso em cenarios de
   falha) e ser inspecionavel via Foxglove/PlotJuggler.

## 4. Arvore de Frames Padrao (REP-105)

```text
map                  (corrigido por SLAM / AMCL — pode dar saltos discretos)
 └── odom            (estimativa continua do EKF — sem saltos, deriva lenta)
      └── base_footprint (projecao no solo, z = 0)
           └── base_link (centro do eixo traseiro — origem do modelo Ackermann)
                ├── imu_link
                ├── lidar_link
                ├── front_left_steer_link  -> front_left_wheel_link
                ├── front_right_steer_link -> front_right_wheel_link
                ├── rear_left_wheel_link
                └── rear_right_wheel_link
```

Adotar o **centro do eixo traseiro** como `base_link` simplifica diretamente as equacoes do modelo
de bicicleta Ackermann:

$$
\dot{x} = v \cos(\theta), \quad
\dot{y} = v \sin(\theta), \quad
\dot{\theta} = \frac{v}{L} \tan(\delta)
$$

onde $L$ e a distancia entre eixos (`wheelbase`), $v$ e a velocidade longitudinal do eixo traseiro
e $\delta$ e o angulo equivalente de estercamento das rodas dianteiras.

## 5. Fronteira com o DauerCollect

- O `DauerNav` nunca inclui headers nem compila codigo do `DauerCollect`.
- Na fase M5, a integracao acontece exclusivamente via interface `vcan0` do kernel Linux usando
  quadros **CAN 29-bit / SAE J1939** (ex.: velocidade da maquina, RPM equivalente, angulo de
  direcao, estado de autonomia/falha).
- Isso permite testar em paralelo: queda de broker MQTT e `SIGKILL` no `DauerCollect` enquanto o
  veiculo continua navegando autonomamente no `DauerNav`.
