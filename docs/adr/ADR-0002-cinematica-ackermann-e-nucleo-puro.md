# ADR-0002 — Cinematica Ackermann e Isolamento do Nucleo C++ Puro

- **Status:** Aceita
- **Data:** 2026-12-29

## Contexto

Veiculos agricolas, tratores e maquinas off-road possuem direcao nao-holonomica (Ackermann), com
restricao de raio minimo de giro — diferente de robos diferenciais de armazem que giram no proprio
eixo. Alem disso, misturar logica matematica diretamente dentro de callbacks do `rclcpp` dificulta
testes deterministicos, uso de sanitizers e reutilizacao em plugins do Nav2.

## Decisao

1. Modelar o veiculo com **cinematica Ackermann** usando o centro do eixo traseiro como origem
   (`base_link`, convencao REP-103).
2. Isolar toda matematica de dominio (`SE(2)`, modelo de bicicleta, geometria Ackermann de roda
   interna/externa, integradores de odometria, e futuramente EKF e lei de controle) na biblioteca
   C++ pura **`dauernav_core`**, que **nao pode incluir nenhum header de ROS 2 ou Gazebo**.
3. Impor essa fronteira automaticamente na CI via `ci/checks/layers.py`.

## Consequencias

- **Positivas:** o nucleo compila e roda testes em milissegundos, pode ser verificado sob
  `ASan + UBSan` sem ruido de bibliotecas de terceiros e pode ser reutilizado tanto pelo no do
  veiculo quanto por plugins futuros do Nav2.
- **Trade-offs:** exige conversao explicita nas bordas entre tipos de dominio do `dauernav_core` e
  mensagens ROS 2 (`geometry_msgs`, `nav_msgs`), o que e desejavel para manter contratos claros.
