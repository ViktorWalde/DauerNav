# ADR-0001 — Repositorio Proprio e Integracao por Fronteira SocketCAN

- **Status:** Aceita
- **Data:** 2026-12-29

## Contexto

O repositorio `Dauer-Collect` implementa um coletor de telemetria edge em C++23 sem dependencias
externas, com matriz de CI propria e regra explicita de manter `DauerSim/` desacoplado e intocado.
O projeto de navegacao autonoma exige ROS 2 Jazzy, Gazebo Harmonic, Nav2 e `colcon`, cuja imagem
Docker, compilador e ciclo de build sao radicalmente diferentes.

## Decisao

1. Organizar os projetos do ecossistema sob uma pasta guarda-chuva local (`/home/hugh/Projects/Dauer/`), mantendo o **DauerNav** em um repositorio Git independente (`/home/hugh/Projects/Dauer/DauerNav`).
2. Manter `Dauer-Collect` (`/home/hugh/Projects/Dauer/Dauer-Collect`) completamente intacto, sem dependencias cruzadas de build, headers ou CI.
3. Realizar a integracao futura entre os sistemas exclusivamente por fronteiras externas reais de protocolo, em processos separados:
   - `DauerNav` -> `Dauer-Collect`: **SocketCAN / `vcan0` em protocolo SAE J1939**;
   - `Dauer-Collect` -> futura `DauerPlatform`: **MQTT / HTTP** (consumidor externo desacoplado).

## Consequencias

- **Positivas:** cada repositorio preserva sua CI rapida e deterministica; o acoplamento entre
  autonomia e telemetria edge reproduz exatamente a arquitetura de maquinas reais.
- **Trade-offs:** definicoes de PGN/SPN compartilhadas precisam ser mantidas consistentes por
  contrato explicito (documentado e testado na integracao), sem compartilhar headers internos.
