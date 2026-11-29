#!/bin/bash
# Launch GsplatRender (TCP renderer + ROS 1 bridge) in its own container.
#
# Usage:
#   bash scripts/runtime/gsplat.sh --ply scene.ply [options]
#
# Options:
#   --name NAME       容器名，默认 robokit-gsplat
#   --ply FILE        PLY 场景（必填）
#   --odom-topic T    GsplatRender 订阅的 odom 话题，默认 /super/sim/lidar_slam/odom
#   --log-dir DIR     宿主日志目录；设置后写 gsplat_renderer.log
#   -d, --detach      后台运行；默认前台运行且退出后删除容器
#   -- ARGS...        其余参数原样传给 gsplat_render_tcp.py
#
# Env: IMAGE（默认 robokit:latest）、DISPLAY、ROS_MASTER_URI

set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"

NAME="robokit-gsplat"
PLY_FILE=""
ODOM_TOPIC="/super/sim/lidar_slam/odom"
LOG_DIR=""
DETACH=0
RENDERER_ARGS=()

usage() {
    cat >&2 <<'EOF'
用法: bash scripts/runtime/gsplat.sh --ply FILE [选项]

选项:
  --name NAME       容器名，默认 robokit-gsplat
  --ply FILE        PLY 场景（必填）
  --odom-topic T    odom 话题，默认 /super/sim/lidar_slam/odom
  --log-dir DIR     宿主日志目录；设置后写 gsplat_renderer.log
  -d, --detach      后台运行
  -- ARGS...        其余参数原样传给 gsplat_render_tcp.py
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --name)
            [ "$#" -ge 2 ] || die "--name 需要参数"
            NAME="$2"
            shift 2
            ;;
        --ply)
            [ "$#" -ge 2 ] || die "--ply 需要参数"
            PLY_FILE="$2"
            shift 2
            ;;
        --odom-topic)
            [ "$#" -ge 2 ] || die "--odom-topic 需要参数"
            ODOM_TOPIC="$2"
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
        --)
            shift
            RENDERER_ARGS=("$@")
            break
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

[ -n "$PLY_FILE" ] || { usage; exit 2; }
[ -f "$PLY_FILE" ] || die "PLY 文件不存在: $PLY_FILE"

require_docker
require_image
common_container_args
log_mount_args

PLY_ABS="$(realpath "$PLY_FILE")"
ARGS=(
    --gpus all
    "${COMMON_ARGS[@]}"
    "${LOG_ARGS[@]}"
    -e "GSPLAT_ODOM_TOPIC=$ODOM_TOPIC"
    --name "$NAME"
    -v "$PLY_ABS:/data/scene.ply:ro"
    -v "$ROBOKIT_ROOT/tools/GsplatRender/runtime:/opt/gsplat-render/runtime:ro"
    -v "$ROBOKIT_ROOT/tools/GsplatRender/config:/opt/gsplat-render/config:ro"
    -v "$ROBOKIT_ROOT/tools/GsplatRender/docker/entrypoint.sh:/opt/gsplat-render/docker/entrypoint.sh:ro"
    --entrypoint /opt/gsplat-render/docker/entrypoint.sh
    "$IMAGE" /data/scene.ply
)
if [ "${#RENDERER_ARGS[@]}" -gt 0 ]; then
    ARGS+=("${RENDERER_ARGS[@]}")
fi

if [ "$DETACH" -eq 1 ]; then
    docker run -d "${ARGS[@]}"
    info "GsplatRender 容器已启动: $NAME"
    echo "查看日志: docker logs -f $NAME"
    echo "停止: docker rm -f $NAME"
elif [ -n "$LOG_DIR" ]; then
    docker run --rm "${ARGS[@]}" 2>&1 | tee -a "$LOG_DIR/gsplat_renderer.log"
else
    docker run --rm "${ARGS[@]}"
fi
