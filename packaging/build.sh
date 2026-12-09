#!/usr/bin/env bash
# Daedalus 发行包宿主机构建入口（需要 Docker）。
#
# 用法：packaging/build.sh <humble|jazzy|lyrical> [版本号]
#   humble  -> Ubuntu 22.04 / ROS 2 Humble
#   jazzy   -> Ubuntu 24.04 / ROS 2 Jazzy
#   lyrical -> Ubuntu 26.04 / ROS 2 Lyrical
#
# 产物写到仓库根的 dist/。GitHub Actions 的 release workflow 调用的就是本脚本，
# 本地有 Docker 时可以单独复现单个发行版的构建。
set -euo pipefail

DISTRO="${1:?usage: packaging/build.sh <humble|jazzy|lyrical> [version]}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="daedalus-build:${DISTRO}"

export MSYS_NO_PATHCONV=1   # Git Bash 下防止 -v 路径被改写；Linux 无影响

docker build \
    -f "$REPO_DIR/packaging/Dockerfile" \
    --build-arg BASE="ros:${DISTRO}-ros-base" \
    -t "$IMAGE" \
    "$REPO_DIR/packaging"

mkdir -p "$REPO_DIR/dist"
docker run --rm \
    -v "$REPO_DIR":/src:ro \
    -v "$REPO_DIR/dist":/out \
    "$IMAGE" "$DISTRO" "${2:-}"
