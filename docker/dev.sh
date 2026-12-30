#!/usr/bin/env bash
#
# Launches the interactive DauerNav development container (ROS 2 Jazzy + Gazebo Harmonic +
# Nav2 + Foxglove) with AMD 3D acceleration (/dev/dri) and X11/Wayland GUI forwarding.
#
# Usage:
#   ./docker/dev.sh              # opens an interactive bash shell in /workspace
#   ./docker/dev.sh <command>    # executes a single command inside the dev container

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
  printf '== Building development image %s ==\n' "$IMAGE"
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

# Pass through AMD GPU acceleration (/dev/dri) when available on the host.
if [[ -d /dev/dri ]]; then
  docker_args+=(--device /dev/dri:/dev/dri)
  if getent group video >/dev/null 2>&1; then
    docker_args+=(--group-add "$(getent group video | cut -d: -f3)")
  fi
  if getent group render >/dev/null 2>&1; then
    docker_args+=(--group-add "$(getent group render | cut -d: -f3)")
  fi
fi

# Pass through X11 socket when available (Gazebo / RViz2 / PlotJuggler).
if [[ -d /tmp/.X11-unix ]]; then
  docker_args+=(--volume /tmp/.X11-unix:/tmp/.X11-unix:rw)
fi

if [[ $# -eq 0 ]]; then
  exec docker run "${docker_args[@]}" "$IMAGE" bash
else
  exec docker run "${docker_args[@]}" "$IMAGE" bash -c "set +u; source /opt/ros/jazzy/setup.bash; set -u; $*"
fi
