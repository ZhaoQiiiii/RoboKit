#!/bin/bash
# LidarRender launcher and arg builder.
#
# Usage (standalone):
#   bash scripts/runtime/run_lidar.sh --pcd scene.pcd [options]
#
# run.sh sources this file and calls lidar_prepare_args() instead of main.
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
source "$(dirname "${BASH_SOURCE[0]}")/run_common.sh"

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
用法: bash scripts/runtime/run_lidar.sh --pcd FILE [选项]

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

# Fills the global LIDAR_ARGS with the docker arguments this tool needs.
# mount_code=1 adds the host code/config/entrypoint bind mounts used by the
# standalone debug entry; run.sh passes 0 and uses the image contents.
lidar_prepare_args() {
    local pcd_abs="$1"
    local odom_topic="$2"
    local local_topic="$3"
    local global_topic="$4"
    local use_xvfb="$5"
    local mount_code="$6"

    [ -f "$pcd_abs" ] || die "场景文件不存在: $pcd_abs"

    # 端口是 renderer ↔ bridge 的内部通道；默认端口被占用时自动顺延。
    if [ -z "${LIDAR_POSE_PORT:-}" ] || [ -z "${LIDAR_CLOUD_PORT:-}" ]; then
        robokit_reserve_auto 19082 2 || die "19082 附近没有可用的 renderer 端口"
        LIDAR_POSE_PORT="${ROBOKIT_PORTS[0]}"
        LIDAR_CLOUD_PORT="${ROBOKIT_PORTS[1]}"
        export LIDAR_POSE_PORT LIDAR_CLOUD_PORT
        info "[ports] lidar pose=$LIDAR_POSE_PORT cloud=$LIDAR_CLOUD_PORT"
    fi

    LIDAR_ARGS=(
        -e "LIDAR_POSE_PORT=$LIDAR_POSE_PORT"
        -e "LIDAR_CLOUD_PORT=$LIDAR_CLOUD_PORT"
        -e "LIDAR_ODOM_TOPIC=$odom_topic"
        -e "LIDAR_LOCAL_TOPIC=$local_topic"
        -e "LIDAR_GLOBAL_TOPIC=$global_topic"
        -e "LIDAR_USE_XVFB=$use_xvfb"
        -v "$pcd_abs:/data/scene.pcd:ro"
    )
    if [ "$mount_code" -eq 1 ]; then
        LIDAR_ARGS+=(
            -v "$ROBOKIT_ROOT/tools/LidarRender/runtime:/opt/lidar-render/runtime:ro"
            -v "$ROBOKIT_ROOT/tools/LidarRender/config:/opt/lidar-render/config:ro"
            -v "$ROBOKIT_ROOT/docker/entrypoint.sh:/opt/robokit/docker/entrypoint.sh:ro"
        )
    fi
}

main() {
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

    require_docker
    require_image
    common_container_args
    log_mount_args

    lidar_prepare_args "$(realpath "$PCD_FILE")" "$ODOM_TOPIC" "$LOCAL_TOPIC" \
        "$GLOBAL_TOPIC" "$USE_XVFB" 1

    if [ -n "${DISPLAY:-}" ]; then
        command -v xhost >/dev/null 2>&1 && xhost +local: >/dev/null 2>&1 || true
    fi

    local -a args=(
        --gpus all
        "${COMMON_ARGS[@]}"
        "${LOG_ARGS[@]}"
        "${LIDAR_ARGS[@]}"
        --name "$NAME"
        --entrypoint /opt/robokit/docker/entrypoint.sh
        "$IMAGE" lidar /data/scene.pcd
    )

    if [ "$DETACH" -eq 1 ]; then
        docker run -d "${args[@]}"
        robokit_hold_reservations "$NAME"
        info "LidarRender 容器已启动: $NAME"
        echo "查看日志: docker logs -f $NAME"
        echo "停止: docker rm -f $NAME"
    elif [ -n "$LOG_DIR" ]; then
        docker run --rm "${args[@]}" 2>&1 | tee -a "$LOG_DIR/lidar_render.log"
    else
        docker run --rm "${args[@]}"
    fi
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
fi
