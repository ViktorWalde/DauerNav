#!/usr/bin/env bash
#
# Abre o ambiente interativo de desenvolvimento do DauerNav (ROS 2 Jazzy + Gazebo Harmonic +
# Nav2 + Foxglove), com suporte a aceleracao 3D AMD (/dev/dri) e janelas X11/Wayland.
#
# Uso:
#   ./docker/dev.sh              # abre bash interativo no /workspace
#   ./docker/dev.sh <comando>    # executa comando unico dentro do container dev

set -euo pipefail

REPOSITORY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly REPOSITORY_ROOT

image_tag() {
  local digest
  digest=$(sha256sum "${REPOSITORY_ROOT}/docker/Dockerfile" | cut -c1-12)
  printf 'dauernav-dev:%s' "$digest"
}

IMAGE="$(image_tag)"
readonly IMAGE

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  printf '== Construindo imagem de desenvolvimento %s ==\n' "$IMAGE"
  docker build --target dev --tag "$IMAGE" "${REPOSITORY_ROOT}/docker"
fi

docker_args=(
  --rm
  --init
  --interactive
  --tty
  --name "dauernav-dev-$$"
  --user "$(id -u):$(id -g)"
  --network host
  --ipc host
  --env "HOME=/tmp"
  --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}"
  --env "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
  --env "DISPLAY=${DISPLAY:-}"
  --env "QT_X11_NO_MITSHM=1"
  --volume "${REPOSITORY_ROOT}:/workspace"
  --workdir /workspace
)

# Passa aceleracao grafica AMD (/dev/dri) quando disponivel no host.
if [[ -d /dev/dri ]]; then
  docker_args+=(--device /dev/dri:/dev/dri)
  if getent group video >/dev/null 2>&1; then
    docker_args+=(--group-add "$(getent group video | cut -d: -f3)")
  fi
  if getent group render >/dev/null 2>&1; then
    docker_args+=(--group-add "$(getent group render | cut -d: -f3)")
  fi
fi

# Passa socket X11 quando disponivel (Gazebo / RViz2 / PlotJuggler).
if [[ -d /tmp/.X11-unix ]]; then
  docker_args+=(--volume /tmp/.X11-unix:/tmp/.X11-unix:rw)
fi

if [[ $# -eq 0 ]]; then
  exec docker run "${docker_args[@]}" "$IMAGE" bash
else
  exec docker run "${docker_args[@]}" "$IMAGE" bash -c "set +u; source /opt/ros/jazzy/setup.bash; set -u; $*"
fi
