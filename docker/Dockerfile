# Multi-stage Docker image for DauerNav:
# - target `ci`:  lean image used by local CI (ci/run-local.sh) and GitHub Actions.
# - target `dev`: extends `ci` with Gazebo Harmonic, Nav2, SLAM, EKF, RViz2, Foxglove,
#                 and Mesa/Vulkan drivers for AMD Radeon 680M acceleration via /dev/dri.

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
    liburdfdom-tools \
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
    ros-jazzy-xacro \
    shellcheck \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

# -----------------------------------------------------------------------------
# Interactive development stage (Gazebo Harmonic + Nav2 + Observability)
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
    && rm -rf /var/lib/apt/lists/*

# Source ROS 2 automatically in interactive shells inside the dev container.
RUN printf '%s\n' \
    'source /opt/ros/jazzy/setup.bash' \
    'if [ -f /workspace/install/setup.bash ]; then source /workspace/install/setup.bash; fi' \
    >> /etc/bash.bashrc

WORKDIR /workspace
