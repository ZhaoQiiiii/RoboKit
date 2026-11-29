#!/bin/bash
# Launch LidarRender (C++ TCP renderer + ROS 1 bridge) in its own container.
#
# Usage:
#   bash scripts/runtime/lidar.sh --pcd scene.pcd [options]
#
# Options:
#   --name NAME        容器名，默认 robokit-lidar
#   --pcd FILE         PCD 或点云 PLY（必填）
#   --odom-topic T     订阅的 odom 话题，默认 /super/sim/lidar_slam/odom
#   --local-topic T    局部点云输出话题，默认 /super/sim/cloud_registered
#   --global-topic T   全局点云输出话题，默认 /super/sim/global_pc
#   --use-xvfb         没有 DISPLAY 时用 xvfb-run
#   --log-dir DIR      宿主日志目录；设置后写 lidar_render.log
#   -d, --detach       后台运行；默认前台运行且退出后删除容器
#
# Env: IMAGE（默认 robokit:latest）、DISPLAY、ROS_MASTER_URI

set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"

NAME="robokit-lidar"
PCD_FILE=""
ODOM_TOPIC="/super/sim/lidar_slam/odom"
LOCAL_TOPIC="/super/sim/cloud_registered"
GLOBAL_TOPIC="/super/sim/global_pc"
USE_XVFB=0
LOG_DIR=""
DETACH=0

usage() {
    cat >&2 <<'EOF'
用法: bash scripts/runtime/lidar.sh --pcd FILE [选项]

选项:
  --name NAME        容器名，默认 robokit-lidar
  --pcd FILE         PCD 或点云 PLY（必填）
  --odom-topic T     odom 话题，默认 /super/sim/lidar_slam/odom
  --local-topic T    局部点云输出话题，默认 /super/sim/cloud_registered
  --global-topic T   全局点云输出话题，默认 /super/sim/global_pc
  --use-xvfb         没有 DISPLAY 时用 xvfb-run
  --log-dir DIR      宿主日志目录；设置后写 lidar_render.log
  -d, --detach       后台运行
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --name)
            [ "$#" -ge 2 ] || die "--name 需要参数"
            NAME="$2"
            shift 2
            ;;
        --pcd)
            [ "$#" -ge 2 ] || die "--pcd 需要参数"
            PCD_FILE="$2"
            shift 2
            ;;
        --odom-topic)
            [ "$#" -ge 2 ] || die "--odom-topic 需要参数"
            ODOM_TOPIC="$2"
            shift 2
            ;;
        --local-topic)
            [ "$#" -ge 2 ] || die "--local-topic 需要参数"
            LOCAL_TOPIC="$2"
            shift 2
            ;;
        --global-topic)
            [ "$#" -ge 2 ] || die "--global-topic 需要参数"
            GLOBAL_TOPIC="$2"
            shift 2
            ;;
        --use-xvfb)
            USE_XVFB=1
            shift
            ;;
        --log-dir)
            [ "$#" -ge 2 ] || die "--log-dir 需要参数"
            LOG_DIR="$2"
            shift 2
            ;;
        -d|--detach)
            DETACH=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            usage
            die "未知选项 $1"
            ;;
    esac
done

[ -n "$PCD_FILE" ] || { usage; exit 2; }
[ -f "$PCD_FILE" ] || die "场景文件不存在: $PCD_FILE"

require_docker
require_image
common_container_args
log_mount_args

PCD_ABS="$(realpath "$PCD_FILE")"
ARGS=(
    --gpus all
    "${COMMON_ARGS[@]}"
    "${LOG_ARGS[@]}"
    -e "LIDAR_ODOM_TOPIC=$ODOM_TOPIC"
    -e "LIDAR_LOCAL_TOPIC=$LOCAL_TOPIC"
    -e "LIDAR_GLOBAL_TOPIC=$GLOBAL_TOPIC"
    -e "LIDAR_USE_XVFB=$USE_XVFB"
    --name "$NAME"
    -v "$PCD_ABS:/data/scene.pcd:ro"
    -v "$ROBOKIT_ROOT/tools/LidarRender/runtime:/opt/lidar-render/runtime:ro"
    -v "$ROBOKIT_ROOT/tools/LidarRender/config:/opt/lidar-render/config:ro"
    -v "$ROBOKIT_ROOT/tools/LidarRender/docker/entrypoint.sh:/opt/lidar-render/docker/entrypoint.sh:ro"
    --entrypoint /opt/lidar-render/docker/entrypoint.sh
    "$IMAGE" /data/scene.pcd
)

if [ -n "${DISPLAY:-}" ]; then
    command -v xhost >/dev/null 2>&1 && xhost +local: >/dev/null 2>&1 || true
fi

if [ "$DETACH" -eq 1 ]; then
    docker run -d "${ARGS[@]}"
    info "LidarRender 容器已启动: $NAME"
    echo "查看日志: docker logs -f $NAME"
    echo "停止: docker rm -f $NAME"
elif [ -n "$LOG_DIR" ]; then
    docker run --rm "${ARGS[@]}" 2>&1 | tee -a "$LOG_DIR/lidar_render.log"
else
    docker run --rm "${ARGS[@]}"
fi
