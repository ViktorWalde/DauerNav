# Imagem multi-estagio do DauerNav:
# - target `ci`:  enxuto, usado pela CI local (ci/run-local.sh) e pelo GitHub Actions.
# - target `dev`: herda `ci` e adiciona Gazebo Harmonic, Nav2, SLAM, EKF, RViz2, Foxglove e
#                 drivers Mesa/Vulkan para aceleracao na AMD Radeon 680M via /dev/dri.

FROM ros:jazzy-ros-base AS ci

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=UTC
ENV LC_ALL=C.UTF-8
ENV LANG=C.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    can-utils \
    ccache \
    clang \
    clang-format \
    clang-tidy \
    cmake \
    cppcheck \
    git \
    libclang-rt-18-dev \
    libgtest-dev \
    ninja-build \
    python3-colcon-common-extensions \
    python3-pytest \
    ros-jazzy-ament-cmake-gtest \
    ros-jazzy-geometry-msgs \
    ros-jazzy-lifecycle-msgs \
    ros-jazzy-nav-msgs \
    ros-jazzy-rclcpp-lifecycle \
    ros-jazzy-tf2 \
    ros-jazzy-tf2-geometry-msgs \
    shellcheck \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

# -----------------------------------------------------------------------------
# Estagio interativo de desenvolvimento (Gazebo Harmonic + Nav2 + Observabilidade)
# -----------------------------------------------------------------------------
FROM ci AS dev

RUN apt-get update && apt-get install -y --no-install-recommends \
    bash-completion \
    libgl1 \
    libglx-mesa0 \
    mesa-utils \
    mesa-vulkan-drivers \
    ros-jazzy-foxglove-bridge \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-nav2-bringup \
    ros-jazzy-navigation2 \
    ros-jazzy-plotjuggler-ros \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-robot-localization \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-ros-gz \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-rviz2 \
    ros-jazzy-slam-toolbox \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

# Carrega ROS 2 automaticamente em shells interativos do ambiente dev.
RUN printf '%s\n' \
    'source /opt/ros/jazzy/setup.bash' \
    'if [ -f /workspace/install/setup.bash ]; then source /workspace/install/setup.bash; fi' \
    >> /etc/bash.bashrc

WORKDIR /workspace
