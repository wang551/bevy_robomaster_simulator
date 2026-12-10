#!/usr/bin/env bash
# Daedalus 发行包构建入口。在 packaging/Dockerfile 构建的镜像内运行：
#
#   docker run --rm -v "$REPO":/src:ro -v "$REPO/dist":/out <image> <distro> [version]
#
# /src 只读挂载仓库；所有不干净的东西（colcon build/install/log、cargo target）
# 都放在 /work，只有最终 tarball 写进 /out。
set -euo pipefail

SRC=/src
OUT=/out
WORK=/work

DISTRO="${1:?usage: build-in-container.sh <ros-distro> [version]}"
# safe.directory: the mounted repo is owned by a different UID inside the container
VERSION="${2:-$(git -C "$SRC" -c safe.directory="$SRC" describe --tags --always 2>/dev/null || echo dev)}"

# ros 官方镜像自带 ROS_DISTRO 环境变量；对不上的话说明 base 镜像选错了
if [ -n "${ROS_DISTRO:-}" ] && [ "${ROS_DISTRO}" != "$DISTRO" ]; then
    echo "ERROR: base image is ROS_DISTRO=${ROS_DISTRO}, but build was asked for ${DISTRO}" >&2
    exit 1
fi

# ROS setup scripts reference unset debug vars (AMENT_TRACE_SETUP_FILES etc.),
# which aborts under `set -u`; drop -u for the duration of sourcing.
set +u
source "/opt/ros/${DISTRO}/setup.bash"
set -u
export IDL_PACKAGE_FILTER="rm_interfaces;builtin_interfaces;geometry_msgs;sensor_msgs;std_msgs;visualization_msgs;tf2_msgs;nav_msgs"

mkdir -p "$WORK" "$OUT"

echo "=== [1/4] colcon build rm_interfaces ==="
# --merge-install: flat install/ layout (install/lib, install/share) so the
# packaged overlay is a single relocatable ament prefix; run.sh relies on it.
colcon build \
    --base-paths "$SRC/rm_interfaces" \
    --build-base "$WORK/colcon-build" \
    --install-base "$WORK/install" \
    --merge-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
# overlay 供 r2r 的 build 脚本发现自定义消息（AMENT_PREFIX_PATH）
# 同样要在无 -u 环境下 source（setup.bash 会链到 underlay 的 ROS 脚本）
set +u
source "$WORK/install/setup.bash"
set -u

echo "=== [2/4] cargo build (standalone binary, no dynamic-linking) ==="
export CARGO_TARGET_DIR="$WORK/target"
cd "$SRC"
cargo build --release --locked --no-default-features --features ros2 --bin daedalus
BIN="$WORK/target/release/daedalus"

# 独立二进制自检：不许有 bevy 动态库 / 工具链动态 std，不许有解析不到的 so
if ldd "$BIN" | grep -Eiq 'bevy_dylib|libstd-.*\.so'; then
    echo "ERROR: binary links against bevy_dylib / dynamic rust std — the dynamic-linking feature leaked into the release build" >&2
    ldd "$BIN" | grep -Ei 'bevy_dylib|libstd-.*\.so' >&2
    exit 1
fi
if ldd "$BIN" 2>&1 | grep -q 'not found'; then
    echo "ERROR: unresolved shared libraries:" >&2
    ldd "$BIN" 2>&1 | grep 'not found' >&2
    exit 1
fi

case "$DISTRO" in
    humble)  UBUNTU=22.04 ;;
    jazzy)   UBUNTU=24.04 ;;
    lyrical) UBUNTU=26.04 ;;
    *)       UBUNTU=unknown ;;
esac
NAME="daedalus-${VERSION}-ubuntu${UBUNTU}-${DISTRO}-x86_64"

echo "=== [3/4] assemble tarball $NAME.tar.gz ==="
STAGE="$WORK/$NAME"
mkdir -p "$STAGE"
cp "$BIN" "$STAGE/daedalus"
cp -r "$SRC/assets" "$STAGE/assets"
cp "$SRC/config.toml" "$SRC/LICENSE" "$STAGE/"
mkdir -p "$STAGE/docs"
cp "$SRC/docs/user-guide.md" "$STAGE/docs/user-guide.md"
cp -r "$WORK/install" "$STAGE/install"
sed -e "s/@ROS_DISTRO@/${DISTRO}/g" -e "s/@UBUNTU@/${UBUNTU}/g" \
    "$SRC/packaging/run.sh.in" > "$STAGE/run.sh"
sed -e "s/@ROS_DISTRO@/${DISTRO}/g" -e "s/@UBUNTU@/${UBUNTU}/g" \
    "$SRC/packaging/README.md.in" > "$STAGE/README.md"
chmod +x "$STAGE/daedalus" "$STAGE/run.sh"
tar -C "$WORK" -czf "$OUT/$NAME.tar.gz" "$NAME"

echo "=== [4/4] smoke test (Xvfb + software Vulkan, headless CI) ==="
SMOKE="$WORK/smoke"
mkdir -p "$SMOKE"
tar -C "$SMOKE" -xzf "$OUT/$NAME.tar.gz"
# 干净环境 + 从 / 启动（不在包目录里），专门验证：
#   - run.sh 能自行 source ROS 环境、注入 overlay
#   - 二进制不依赖 cargo run 注入的任何路径
#   - config.toml 的 exe 目录回退生效（cwd 下没有该文件）
# ROS2Plugin 在插件构建期就完成 r2r 节点与全部话题的创建，成功后打印
# "ROS2 integration enabled"——这句出现即证明 librcl/rmw 加载、类型支持可用。
# 无 GPU/音频设备下 bevy 的告警可忽略；timeout 退出码 124 属预期。
LOG="$WORK/smoke.log"
cd /
env -i HOME=/root TERM=xterm \
    PATH=/usr/local/cargo/bin:/usr/local/bin:/usr/bin:/bin \
    xvfb-run -a timeout 60 "$SMOKE/$NAME/run.sh" >"$LOG" 2>&1 || true

if ! grep -q "ROS2 integration enabled" "$LOG"; then
    echo "ERROR: smoke test did not reach ROS2 init, log tail:" >&2
    tail -40 "$LOG" >&2
    exit 1
fi
if grep -q "error while loading shared libraries" "$LOG"; then
    echo "ERROR: smoke test hit a shared-library load failure, log tail:" >&2
    tail -40 "$LOG" >&2
    exit 1
fi
if grep -qi "Failed to load config.toml" "$LOG"; then
    echo "ERROR: smoke test fell back to default config (exe-dir fallback broken), log tail:" >&2
    tail -40 "$LOG" >&2
    exit 1
fi
echo "smoke test OK: ROS2 node initialized, standalone launch verified"

ls -lh "$OUT/$NAME.tar.gz"
