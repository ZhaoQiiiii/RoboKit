#!/bin/bash
# Rerun bridge launcher and arg builder.
#
# The bridge settings are read from ROBOKIT_RERUN_* environment variables
# (run.sh exports them from its YAML config); unset variables keep the
# container entrypoint's defaults.
#
# Usage (standalone):
#   ROBOKIT_RERUN_URL=rerun+http://127.0.0.1:9877/proxy \
#       bash scripts/runtime/run_rerun_bridge.sh [--config example] [--name NAME] [--log-dir DIR] [-d]
#
# run.sh sources this file and calls rerun_prepare_args() instead of main.
#
# Options:
#   --config NAME_OR_PATH  话题配置：内置名称（example）或宿主 YAML 路径
#   --name NAME    容器名，默认 robokit-rerun
#   --log-dir DIR  宿主日志目录；设置后写 rerun_bridge.log
#   -d, --detach   后台运行；默认前台运行且退出后删除容器
#
# Env: IMAGE（默认 robokit:latest）、ROS_MASTER_URI、ROBOKIT_RERUN_*

set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/run_common.sh"

NAME="robokit-rerun"
CONFIG=""
LOG_DIR=""
DETACH=0

usage() {
    cat >&2 <<'EOF'
用法: bash scripts/runtime/run_rerun_bridge.sh [--config NAME_OR_PATH] [--name NAME] [--log-dir DIR] [-d]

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

# Fills the global RERUN_ARGS with the docker arguments this tool needs and
# reserves the bridge's fixed sink port 19084. Returns 1 if config is invalid
# or the port is taken.
rerun_prepare_args() {
    local config="$1"

    RERUN_ARGS=(-e "ROBOKIT_RERUN=1")
    if [ -n "$config" ]; then
        if [ -f "$config" ]; then
            local config_abs
            config_abs="$(cd "$(dirname "$config")" && pwd)/$(basename "$config")"
            RERUN_ARGS+=(-v "$config_abs:/opt/rerun-bridge/config/_user.yaml:ro")
            export ROBOKIT_RERUN_CONFIG="_user.yaml"
        elif [[ "$config" == */* ]]; then
            echo "错误: 配置文件不存在: $config" >&2
            return 1
        else
            export ROBOKIT_RERUN_CONFIG="$config"
            RERUN_ARGS+=(-v "$ROBOKIT_ROOT/tools/RerunBridge/config:/opt/rerun-bridge/config:ro")
        fi
    else
        RERUN_ARGS+=(-v "$ROBOKIT_ROOT/tools/RerunBridge/config:/opt/rerun-bridge/config:ro")
    fi

    local var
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
            RERUN_ARGS+=(-e "$var=${!var}")
        fi
    done

    if [ -n "${ROS_MASTER_URI:-}" ]; then
        RERUN_ARGS+=(-e "ROS_MASTER_URI=$ROS_MASTER_URI")
    fi

    robokit_reserve_ports 19084 || return 1
}

main() {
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

    require_docker
    require_image
    log_mount_args

    rerun_prepare_args "$CONFIG" || die "Rerun sink 端口 19084 已被占用"

    local -a args=(
        --net=host
        "${RERUN_ARGS[@]}"
        "${LOG_ARGS[@]}"
        --name "$NAME"
        -v "$ROBOKIT_ROOT/docker/entrypoint.sh:/opt/robokit/docker/entrypoint.sh:ro"
        --entrypoint /opt/robokit/docker/entrypoint.sh
        "$IMAGE" rerun
    )

    if [ "$DETACH" -eq 1 ]; then
        docker run -d "${args[@]}"
        robokit_hold_reservations "$NAME"
        info "Rerun bridge 容器已启动: $NAME"
        echo "查看日志: docker logs -f $NAME"
        echo "停止: docker rm -f $NAME"
    elif [ -n "$LOG_DIR" ]; then
        docker run --rm "${args[@]}" 2>&1 | tee -a "$LOG_DIR/rerun_bridge.log"
    else
        docker run --rm "${args[@]}"
    fi
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
fi
