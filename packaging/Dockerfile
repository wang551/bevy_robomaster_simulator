# syntax=docker/dockerfile:1
#
# Daedalus 发行包构建镜像（每个 ROS 发行版一个）。
# 源码不打进镜像：packaging/build.sh 把仓库只读挂到 /src、把 dist/ 挂到 /out，
# 真正的构建由入口脚本 build-in-container.sh 完成。
#
#   docker build -f packaging/Dockerfile \
#       --build-arg BASE=ros:<distro>-ros-base -t daedalus-build:<distro> packaging

ARG BASE=ros:jazzy-ros-base
FROM ${BASE}

ARG RUST_TOOLCHAIN=1.97.1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        pkg-config \
        cmake \
        curl \
        git \
        libclang-dev \
        libudev-dev \
        libasound2-dev \
        # rm_interfaces 的 build/exec 依赖（colcon 不跑 rosdep，必须预装）
        ros-${ROS_DISTRO}-rosidl-default-generators \
        ros-${ROS_DISTRO}-rosidl-default-runtime \
        ros-${ROS_DISTRO}-builtin-interfaces \
        ros-${ROS_DISTRO}-geometry-msgs \
        ros-${ROS_DISTRO}-sensor-msgs \
        ros-${ROS_DISTRO}-std-msgs \
        ros-${ROS_DISTRO}-nav-msgs \
        ros-${ROS_DISTRO}-tf2-msgs \
        ros-${ROS_DISTRO}-visualization-msgs \
        # 冒烟测试：Xvfb 虚拟显示 + mesa 软件 Vulkan（lavapipe）+ X 运行库
        xvfb \
        mesa-vulkan-drivers \
        libvulkan1 \
        libx11-6 \
        libxcursor1 \
        libxkbcommon0 \
        libxkbcommon-x11-0 \
        libxrandr2 \
        libxi6 \
        && rm -rf /var/lib/apt/lists/* \
    # colcon 优先走发行版 apt 包；26.04 起若仓库没有该包则回退 pip
    # （PEP 668 环境需要 --break-system-packages，jammy 的老 pip 不认识该参数）
    && (apt-get update && apt-get install -y --no-install-recommends \
            python3-colcon-common-extensions \
        || pip3 install --break-system-packages colcon-common-extensions \
        || pip3 install colcon-common-extensions) \
    && rm -rf /var/lib/apt/lists/*

ENV RUSTUP_HOME=/usr/local/rustup \
    CARGO_HOME=/usr/local/cargo \
    PATH=/usr/local/cargo/bin:$PATH

RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
        | sh -s -- -y --default-toolchain "${RUST_TOOLCHAIN}" --profile minimal

# r2r 的 build 脚本会对这些变量做哈希缓存，固定下来让镜像层缓存有效
ENV IDL_PACKAGE_FILTER="rm_interfaces;builtin_interfaces;geometry_msgs;sensor_msgs;std_msgs;visualization_msgs;tf2_msgs;nav_msgs"

# --chmod: the source file may not carry the exec bit in git (Windows checkouts),
# and COPY preserves source permissions, so force 0755 explicitly.
COPY --chmod=0755 build-in-container.sh /usr/local/bin/build-in-container.sh
ENTRYPOINT ["/usr/local/bin/build-in-container.sh"]
