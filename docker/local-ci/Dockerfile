# ------------------------------------------------------------------------------
# Local CI image for the smarc2 GitHub Actions workflows.
#
# Used as the `container:` image by the self-hosted workflows in
# .github/workflows/*-local.yaml (runner registered by setup-runner.sh).
# No repo is baked in: the job shallow-clones at run time. The image
# recreates what GitHub's ubuntu-22.04 hosted runners provide to these
# workflows:
#
#   * ROS 2 Humble (ros-base + ros-dev-tools), so that
#     .github/workflows/01_install_ros.sh degenerates into a fast no-op at
#     job time instead of a multi-minute install.
#   * sudo, git, curl, software-properties-common — called directly by the
#     0X_*.sh helper scripts and workflow steps.
#   * tmux — the live-test steps set up tmux pane logging.
#   * mosquitto — the str_json_mqtt_bridge live test starts a local broker.
#   * python3 + pip + pytest — the waraps_officer colcon/pytest tests.
#
# rosdep is deliberately NOT initialized in the image: 04_rosdep.sh runs
# `rosdep init`, which fails on an already-initialized system.
#
# Builds on arm64 (DGX Spark, Apple Silicon) and amd64 alike — ROS 2 Humble
# publishes packages for both. On an x86 host the same file produces a
# matching amd64 image.
#
# Build:
#   docker build -t smarc2/ci-runner:humble \
#     -f docker/local-ci/Dockerfile docker/local-ci
# (the prepare-image job does this on every run; the build context is
# deliberately this small directory rather than the repo, so builds never
# ship the 1.8G .git.)
# ------------------------------------------------------------------------------

FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8

# Base tooling that GitHub's ubuntu-22.04 image ships with and that the
# smarc2 workflows assume is present. The plain ubuntu:22.04 image only has
# `main` enabled, so turn on `universe` first (mosquitto lives there — this
# mirrors 01_install_ros.sh doing the same on CI).
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ca-certificates \
        software-properties-common \
    && add-apt-repository -y universe \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        sudo \
        git \
        curl \
        gnupg \
        lsb-release \
        tmux \
        mosquitto \
        python3 \
        python3-pip \
        python3-pytest \
        build-essential \
        cmake \
        pkg-config \
        locales \
        file \
        less \
        unzip \
    && rm -rf /var/lib/apt/lists/*

# Node.js — act executes JavaScript-based actions (e.g.
# actions/setup-python) by exec'ing `node` inside the job container, the
# same way GitHub's runners do. Version 20 matches the node20 runtime
# declared by the actions used in these workflows.
RUN curl -fsSL https://deb.nodesource.com/setup_20.x | bash - \
    && apt-get install -y --no-install-recommends nodejs \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 Humble via ros-apt-source — same mechanism, and the same pinned
# release, as .github/workflows/01_install_ros.sh. Installed with recommends,
# matching what that script does on CI. python3-rosdep comes from the ROS
# repo (jammy's universe only carries the older python3-rosdep2), which is
# also why 04_rosdep.sh can install it on CI — hence it lives in this layer.
ARG ROS_APT_SOURCE_VERSION=1.3.0
RUN curl -fsSL -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.jammy_all.deb" \
    && apt-get update \
    && dpkg -i /tmp/ros2-apt-source.deb \
    && apt-get update \
    && apt-get install -y \
        ros-humble-ros-base \
        ros-dev-tools \
        python3-rosdep \
        libunwind-dev \
    && rm -f /tmp/ros2-apt-source.deb \
    && rm -rf /var/lib/apt/lists/*

# act execs job steps as the image's default user (root), so the workflows'
# `sudo` calls are no-ops and nothing else needs setting up here.
