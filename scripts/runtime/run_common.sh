#!/bin/bash
# Helpers shared by the RoboKit runtime launch scripts.
#
# Not a launcher itself: source it from gsplat.sh / lidar.sh /
# rerun_bridge.sh / 3d_toolbox.sh.

ROBOKIT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
IMAGE="${IMAGE:-robokit:latest}"
# shellcheck source=../lib/port_alloc.sh
source "$ROBOKIT_ROOT/scripts/lib/port_alloc.sh"

die() {
    echo "错误: $*" >&2
    exit 1
}

info() {
    printf '==> %s\n' "$*"
}

require_docker() {
    command -v docker >/dev/null 2>&1 || die "没有可用的 docker"
    docker info >/dev/null 2>&1 || die "docker daemon 不可用"
}

require_image() {
    docker image inspect "$IMAGE" >/dev/null 2>&1 \
        || die "镜像不存在: $IMAGE；先运行: bash $ROBOKIT_ROOT/scripts/build.sh"
}

# Fills COMMON_ARGS with the flags shared by the GPU containers.
# The caller appends -m/--gpus, --name, --rm and the tool-specific mounts.
common_container_args() {
    COMMON_ARGS=(--net=host -e QT_X11_NO_MITSHM=1 -e NVIDIA_DRIVER_CAPABILITIES=all)
    if [ -n "${DISPLAY:-}" ]; then
        COMMON_ARGS+=(-e "DISPLAY=$DISPLAY" -v "/tmp/.X11-unix:/tmp/.X11-unix:rw")
    fi
    if [ -n "${ROS_MASTER_URI:-}" ]; then
        COMMON_ARGS+=(-e "ROS_MASTER_URI=$ROS_MASTER_URI")
    fi
}

# Fills LOG_ARGS with the /logs mount when LOG_DIR is set.
log_mount_args() {
    LOG_ARGS=()
    if [ -n "${LOG_DIR:-}" ]; then
        mkdir -p "$LOG_DIR"
        LOG_ARGS=(-e "ROBOKIT_LOG_DIR=/logs" -v "$(realpath "$LOG_DIR"):/logs:rw")
    fi
}
