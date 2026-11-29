#!/bin/bash
# Launch the RoboKit Rerun bridge (sink + ROS tee) in its own container.
#
# The bridge settings are read from ROBOKIT_RERUN_* environment variables
# (run.sh sets them from its --rerun-* options); unset variables keep the
# container entrypoint's defaults.
#
# Usage:
#   ROBOKIT_RERUN_URL=rerun+http://127.0.0.1:9877/proxy \
#       bash scripts/runtime/rerun_bridge.sh [--config example] [--name NAME] [--log-dir DIR] [-d]
#
# Options:
#   --config NAME_OR_PATH  话题配置：内置名称（example）或宿主 YAML 路径
#   --name NAME    容器名，默认 robokit-rerun
#   --log-dir DIR  宿主日志目录；设置后写 rerun_bridge.log
#   -d, --detach   后台运行；默认前台运行且退出后删除容器
#
# Env: IMAGE（默认 robokit:latest）、ROS_MASTER_URI、ROBOKIT_RERUN_*

set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"

NAME="robokit-rerun"
CONFIG=""
LOG_DIR=""
DETACH=0

usage() {
    cat >&2 <<'EOF'
用法: bash scripts/runtime/rerun_bridge.sh [--config NAME_OR_PATH] [--name NAME] [--log-dir DIR] [-d]

通过 ROBOKIT_RERUN_* 环境变量传 bridge 配置，例如:
  ROBOKIT_RERUN_CLOUD_TOPICS="/lidar/points@/world/robot/lidar"

话题配置也可以写在 tools/RerunBridge/config/<name>.yaml（内置 example），
用 --config 选择；显式环境变量优先。

选项:
  --config NAME_OR_PATH  话题配置：内置名称（example）或宿主 YAML 路径
  --name NAME    容器名，默认 robokit-rerun
  --log-dir DIR  宿主日志目录；设置后写 rerun_bridge.log
  -d, --detach   后台运行
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --name)
            [ "$#" -ge 2 ] || die "--name 需要参数"
            NAME="$2"
            shift 2
            ;;
        --config)
            [ "$#" -ge 2 ] || die "--config 需要参数"
            CONFIG="$2"
            shift 2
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

CONFIG_MOUNTS=()
MOUNT_CONFIG_DIR=1
if [ -n "$CONFIG" ]; then
    if [ -f "$CONFIG" ]; then
        CONFIG_ABS="$(cd "$(dirname "$CONFIG")" && pwd)/$(basename "$CONFIG")"
        CONFIG_MOUNTS+=(-v "$CONFIG_ABS:/opt/rerun-bridge/config/_user.yaml:ro")
        export ROBOKIT_RERUN_CONFIG="_user.yaml"
        # The config directory is mounted read-only below; a file mount under
        # it cannot create its mountpoint. Use only the single-file mount.
        MOUNT_CONFIG_DIR=0
    elif [[ "$CONFIG" == */* ]]; then
        die "配置文件不存在: $CONFIG"
    else
        export ROBOKIT_RERUN_CONFIG="$CONFIG"
    fi
fi

require_docker
require_image
log_mount_args

ENV_ARGS=(-e "ROBOKIT_RERUN=1")
for var in \
    ROBOKIT_RERUN_CONFIG ROBOKIT_RERUN_URL ROBOKIT_RERUN_SERVE ROBOKIT_RERUN_PORT \
    ROBOKIT_RERUN_APP ROBOKIT_RERUN_RECORDING_ID ROBOKIT_RERUN_ENTITY_PREFIX \
    ROBOKIT_RERUN_WORLD_ROOT ROBOKIT_RERUN_BLUEPRINT ROBOKIT_RERUN_NODE_NAME \
    ROBOKIT_RERUN_SINK \
    ROBOKIT_RERUN_ROBOT_BODY ROBOKIT_RERUN_IMAGE_TOPIC ROBOKIT_RERUN_DEPTH_TOPIC \
    ROBOKIT_RERUN_CAMERA_INFO_TOPIC ROBOKIT_RERUN_CAMERA_INFO_HZ \
    ROBOKIT_RERUN_IMAGE_HZ ROBOKIT_RERUN_DEPTH_HZ ROBOKIT_RERUN_PATH_HZ \
    ROBOKIT_RERUN_CLOUD_TOPICS ROBOKIT_RERUN_CLOUD_HZ \
    ROBOKIT_RERUN_PATH_TOPICS ROBOKIT_RERUN_ODOM_TOPIC ROBOKIT_RERUN_ODOM_HZ \
    ROBOKIT_RERUN_MARKER_TOPICS ROBOKIT_RERUN_MARKER_ARRAY_TOPICS \
    ROBOKIT_RERUN_MARKER_HZ ROBOKIT_RERUN_MAX_POINTS; do
    if [ -n "${!var+x}" ]; then
        ENV_ARGS+=(-e "$var=${!var}")
    fi
done

ARGS=(
    --net=host
    "${ENV_ARGS[@]}"
    "${LOG_ARGS[@]}"
    --name "$NAME"
)
if [ "$MOUNT_CONFIG_DIR" -eq 1 ]; then
    ARGS+=(-v "$ROBOKIT_ROOT/tools/RerunBridge/config:/opt/rerun-bridge/config:ro")
fi
ARGS+=("${CONFIG_MOUNTS[@]}")
if [ -n "${ROS_MASTER_URI:-}" ]; then
    ARGS+=(-e "ROS_MASTER_URI=$ROS_MASTER_URI")
fi
ARGS+=(--entrypoint /opt/rerun-bridge/docker/entrypoint.sh "$IMAGE")

if [ "$DETACH" -eq 1 ]; then
    docker run -d "${ARGS[@]}"
    info "Rerun bridge 容器已启动: $NAME"
    echo "查看日志: docker logs -f $NAME"
    echo "停止: docker rm -f $NAME"
elif [ -n "$LOG_DIR" ]; then
    docker run --rm "${ARGS[@]}" 2>&1 | tee -a "$LOG_DIR/rerun_bridge.log"
else
    docker run --rm "${ARGS[@]}"
fi
