#!/bin/bash
# RoboKit launcher dispatcher: starts GsplatRender, LidarRender, the Rerun
# bridge and the 3D Toolbox, each through its own script in scripts/runtime/.
#
# Usage:
#   bash scripts/run.sh --ply scene.ply [--pcd scene.pcd] [--rerun-config PROFILE] [--toolbox]
#
# Options:
#   --name NAME         容器名前缀，默认 robokit；实际容器为
#                       <NAME>-gsplat、<NAME>-lidar、<NAME>-rerun
#   --ply FILE          PLY 场景（GsplatRender）
#   --pcd FILE          PCD 或点云 PLY（LidarRender）
#   --odom-topic T      两个 renderer 订阅的 odom 话题，默认 /super/sim/lidar_slam/odom
#   --lidar-odom-topic T 单独指定 LidarRender 的 odom 话题
#   --lidar-local-topic T / --lidar-global-topic T   LidarRender 点云输出话题
#   --log-dir DIR       宿主日志目录，挂载到容器 /logs
#   --rerun-config NAME_OR_PATH
#                       启动 Rerun bridge：内置名称或宿主 YAML 路径
#                       （其余 --rerun-* 覆盖项见 --help）
#   --toolbox            同时启动 3D Toolbox（bun run dev）
#   -d, --detach         后台运行；默认前台运行且退出时清理容器
#   -h, --help
#
# 至少给出 --ply、--pcd、--toolbox 或 --rerun-* 之一。
#
# 环境变量:
#   IMAGE          镜像名，默认 robokit:latest
#   ROS_MASTER_URI 设置时透传给容器

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUNTIME_DIR="$ROOT/scripts/runtime"
IMAGE="${IMAGE:-robokit:latest}"
NAME="${NAME:-robokit}"
ODOM_TOPIC="/super/sim/lidar_slam/odom"
LIDAR_ODOM_TOPIC=""
LIDAR_LOCAL_TOPIC="/super/sim/cloud_registered"
LIDAR_GLOBAL_TOPIC="/super/sim/global_pc"
PLY_FILE=""
PCD_FILE=""
LOG_DIR=""
DETACH=0
TOOLBOX=0
RERUN=0
RERUN_CONFIG=""
RERUN_URL=""
RERUN_SERVE=""
RERUN_PORT=""
RERUN_IMAGE_TOPIC=""
RERUN_DEPTH_TOPIC=""
RERUN_CAMERA_INFO_TOPIC=""
RERUN_CAMERA_INFO_HZ=""
RERUN_IMAGE_HZ=""
RERUN_DEPTH_HZ=""
RERUN_PATH_HZ=""
RERUN_CLOUD_TOPICS=""
RERUN_PATH_TOPICS=""
RERUN_CLOUD_HZ=""
RERUN_ODOM_TOPIC=""
RERUN_ODOM_HZ=""
RERUN_MARKER_TOPICS=""
RERUN_MARKER_ARRAY_TOPICS=""
RERUN_MARKER_HZ=""
RERUN_MAX_POINTS=""
RERUN_APP=""
RERUN_RECORDING_ID=""
RERUN_ENTITY_PREFIX=""
RERUN_ROBOT_BODY=""

usage() {
    cat >&2 <<'EOF'
用法: bash scripts/run.sh [选项]

选项:
  --name NAME          容器名前缀，默认 robokit
  --ply FILE           PLY 场景（GsplatRender）
  --pcd FILE           PCD 或点云 PLY（LidarRender）
  --odom-topic T       两个 renderer 订阅的 odom 话题
  --lidar-odom-topic T 单独指定 LidarRender 的 odom 话题
  --lidar-local-topic T / --lidar-global-topic T   LidarRender 点云输出话题
  --log-dir DIR        宿主日志目录
  --rerun-config NAME_OR_PATH
                       话题配置：内置名称或宿主 YAML 路径
                       （显式 --rerun-* 仍可覆盖）
  --rerun-url URL      Rerun gRPC server
  --rerun-serve        让 bridge 自己起 gRPC server
  --rerun-port N       自起 server 的端口
  --rerun-image-topic T / --rerun-depth-topic T
  --rerun-camera-info-topic T[@BASE]
  --rerun-camera-info-hz N
  --rerun-image-hz N / --rerun-depth-hz N / --rerun-path-hz N
  --rerun-cloud-topic T[@BASE]
  --rerun-path-topic T[@BASE]
  --rerun-cloud-hz N
  --rerun-odom-topic T
  --rerun-odom-hz N
  --rerun-marker-topic T[@BASE]
  --rerun-marker-array-topic T[@BASE]
  --rerun-marker-hz N
  --rerun-max-points N
  --rerun-app NAME
  --rerun-recording-id ID
  --rerun-entity-prefix PREFIX
  --rerun-robot-body
  --toolbox            同时启动 3D Toolbox
  -d, --detach         后台运行
  -h, --help

至少给出 --ply、--pcd、--toolbox 或 --rerun-* 之一。
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --name)
            [ "$#" -ge 2 ] || { echo "错误: --name 需要参数" >&2; exit 2; }
            NAME="$2"
            shift 2
            ;;
        --ply)
            [ "$#" -ge 2 ] || { echo "错误: --ply 需要参数" >&2; exit 2; }
            PLY_FILE="$2"
            shift 2
            ;;
        --pcd)
            [ "$#" -ge 2 ] || { echo "错误: --pcd 需要参数" >&2; exit 2; }
            PCD_FILE="$2"
            shift 2
            ;;
        --odom-topic)
            [ "$#" -ge 2 ] || { echo "错误: --odom-topic 需要参数" >&2; exit 2; }
            ODOM_TOPIC="$2"
            shift 2
            ;;
        --lidar-odom-topic)
            [ "$#" -ge 2 ] || { echo "错误: --lidar-odom-topic 需要参数" >&2; exit 2; }
            LIDAR_ODOM_TOPIC="$2"
            shift 2
            ;;
        --lidar-local-topic)
            [ "$#" -ge 2 ] || { echo "错误: --lidar-local-topic 需要参数" >&2; exit 2; }
            LIDAR_LOCAL_TOPIC="$2"
            shift 2
            ;;
        --lidar-global-topic)
            [ "$#" -ge 2 ] || { echo "错误: --lidar-global-topic 需要参数" >&2; exit 2; }
            LIDAR_GLOBAL_TOPIC="$2"
            shift 2
            ;;
        --log-dir)
            [ "$#" -ge 2 ] || { echo "错误: --log-dir 需要参数" >&2; exit 2; }
            LOG_DIR="$2"
            shift 2
            ;;
        --toolbox)
            TOOLBOX=1
            shift
            ;;
        --rerun-config)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-config 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_CONFIG="$2"
            shift 2
            ;;
        --rerun-url)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-url 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_URL="$2"
            shift 2
            ;;
        --rerun-serve)
            RERUN=1
            RERUN_SERVE=1
            shift
            ;;
        --rerun-port)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-port 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_PORT="$2"
            shift 2
            ;;
        --rerun-image-topic)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-image-topic 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_IMAGE_TOPIC="$2"
            shift 2
            ;;
        --rerun-depth-topic)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-depth-topic 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_DEPTH_TOPIC="$2"
            shift 2
            ;;
        --rerun-camera-info-topic)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-camera-info-topic 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_CAMERA_INFO_TOPIC="$2"
            shift 2
            ;;
        --rerun-camera-info-hz)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-camera-info-hz 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_CAMERA_INFO_HZ="$2"
            shift 2
            ;;
        --rerun-image-hz)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-image-hz 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_IMAGE_HZ="$2"
            shift 2
            ;;
        --rerun-depth-hz)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-depth-hz 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_DEPTH_HZ="$2"
            shift 2
            ;;
        --rerun-path-hz)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-path-hz 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_PATH_HZ="$2"
            shift 2
            ;;
        --rerun-cloud-topic)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-cloud-topic 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_CLOUD_TOPICS="$RERUN_CLOUD_TOPICS $2"
            shift 2
            ;;
        --rerun-path-topic)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-path-topic 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_PATH_TOPICS="$RERUN_PATH_TOPICS $2"
            shift 2
            ;;
        --rerun-cloud-hz)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-cloud-hz 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_CLOUD_HZ="$2"
            shift 2
            ;;
        --rerun-odom-topic)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-odom-topic 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_ODOM_TOPIC="$2"
            shift 2
            ;;
        --rerun-odom-hz)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-odom-hz 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_ODOM_HZ="$2"
            shift 2
            ;;
        --rerun-marker-topic)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-marker-topic 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_MARKER_TOPICS="$RERUN_MARKER_TOPICS $2"
            shift 2
            ;;
        --rerun-marker-array-topic)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-marker-array-topic 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_MARKER_ARRAY_TOPICS="$RERUN_MARKER_ARRAY_TOPICS $2"
            shift 2
            ;;
        --rerun-marker-hz)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-marker-hz 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_MARKER_HZ="$2"
            shift 2
            ;;
        --rerun-max-points)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-max-points 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_MAX_POINTS="$2"
            shift 2
            ;;
        --rerun-app)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-app 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_APP="$2"
            shift 2
            ;;
        --rerun-recording-id)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-recording-id 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_RECORDING_ID="$2"
            shift 2
            ;;
        --rerun-entity-prefix)
            [ "$#" -ge 2 ] || { echo "错误: --rerun-entity-prefix 需要参数" >&2; exit 2; }
            RERUN=1
            RERUN_ENTITY_PREFIX="$2"
            shift 2
            ;;
        --rerun-robot-body)
            RERUN=1
            RERUN_ROBOT_BODY=1
            shift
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
            echo "错误: 未知选项 $1" >&2
            usage
            exit 2
            ;;
    esac
done

if [ -z "$PLY_FILE" ] && [ -z "$PCD_FILE" ] && [ "$TOOLBOX" -eq 0 ] && [ "$RERUN" -eq 0 ]; then
    usage
    exit 2
fi

if [ -n "$PLY_FILE" ]; then
    [ -f "$PLY_FILE" ] || { echo "错误: PLY 文件不存在: $PLY_FILE" >&2; exit 1; }
fi
if [ -n "$PCD_FILE" ]; then
    [ -f "$PCD_FILE" ] || { echo "错误: PCD 文件不存在: $PCD_FILE" >&2; exit 1; }
fi
if [ -n "$PLY_FILE" ] || [ -n "$PCD_FILE" ] || [ "$RERUN" -eq 1 ]; then
    command -v docker >/dev/null 2>&1 || { echo "错误: 没有可用的 docker" >&2; exit 1; }
    docker info >/dev/null 2>&1 || { echo "错误: docker daemon 不可用" >&2; exit 1; }
    docker image inspect "$IMAGE" >/dev/null 2>&1 || {
        echo "错误: 镜像不存在: $IMAGE" >&2
        echo "先运行: bash $ROOT/scripts/build.sh" >&2
        exit 1
    }
fi

# Rerun bridge 的话题由 --rerun-config 指定：内置模板在 tools/RerunBridge/config/，
# ZeroAgent profile 在仓库根 configs/rerun/；这里不再补默认值，避免覆盖配置列表。

GS_NAME="$NAME-gsplat"
LIDAR_NAME="$NAME-lidar"
RERUN_NAME="$NAME-rerun"

CALL_ARGS=()
if [ -n "$LOG_DIR" ]; then
    CALL_ARGS+=(--log-dir "$LOG_DIR")
fi
if [ "$DETACH" -eq 1 ]; then
    CALL_ARGS+=(--detach)
fi

export_if_set() {
    if [ -n "$2" ]; then
        export "$1=$2"
    fi
}

if [ "$RERUN" -eq 1 ]; then
    export ROBOKIT_RERUN=1
    export_if_set ROBOKIT_RERUN_CONFIG "$RERUN_CONFIG"
    export_if_set ROBOKIT_RERUN_URL "$RERUN_URL"
    export_if_set ROBOKIT_RERUN_SERVE "$RERUN_SERVE"
    export_if_set ROBOKIT_RERUN_PORT "$RERUN_PORT"
    export_if_set ROBOKIT_RERUN_APP "$RERUN_APP"
    export_if_set ROBOKIT_RERUN_RECORDING_ID "$RERUN_RECORDING_ID"
    export_if_set ROBOKIT_RERUN_ENTITY_PREFIX "$RERUN_ENTITY_PREFIX"
    export_if_set ROBOKIT_RERUN_ROBOT_BODY "$RERUN_ROBOT_BODY"
    export_if_set ROBOKIT_RERUN_IMAGE_TOPIC "$RERUN_IMAGE_TOPIC"
    export_if_set ROBOKIT_RERUN_DEPTH_TOPIC "$RERUN_DEPTH_TOPIC"
    export_if_set ROBOKIT_RERUN_CAMERA_INFO_TOPIC "$RERUN_CAMERA_INFO_TOPIC"
    export_if_set ROBOKIT_RERUN_CAMERA_INFO_HZ "$RERUN_CAMERA_INFO_HZ"
    export_if_set ROBOKIT_RERUN_IMAGE_HZ "$RERUN_IMAGE_HZ"
    export_if_set ROBOKIT_RERUN_DEPTH_HZ "$RERUN_DEPTH_HZ"
    export_if_set ROBOKIT_RERUN_PATH_HZ "$RERUN_PATH_HZ"
    export_if_set ROBOKIT_RERUN_CLOUD_TOPICS "$RERUN_CLOUD_TOPICS"
    export_if_set ROBOKIT_RERUN_CLOUD_HZ "$RERUN_CLOUD_HZ"
    export_if_set ROBOKIT_RERUN_PATH_TOPICS "$RERUN_PATH_TOPICS"
    export_if_set ROBOKIT_RERUN_ODOM_TOPIC "$RERUN_ODOM_TOPIC"
    export_if_set ROBOKIT_RERUN_ODOM_HZ "$RERUN_ODOM_HZ"
    export_if_set ROBOKIT_RERUN_MARKER_TOPICS "$RERUN_MARKER_TOPICS"
    export_if_set ROBOKIT_RERUN_MARKER_ARRAY_TOPICS "$RERUN_MARKER_ARRAY_TOPICS"
    export_if_set ROBOKIT_RERUN_MARKER_HZ "$RERUN_MARKER_HZ"
    export_if_set ROBOKIT_RERUN_MAX_POINTS "$RERUN_MAX_POINTS"
fi

# 清掉上次运行残留的容器（包括旧版单容器 NAME）。
docker rm -f "$NAME" "$GS_NAME" "$LIDAR_NAME" "$RERUN_NAME" >/dev/null 2>&1 || true

pids=()
TOOLBOX_PID=""

BRIDGE_CALL_ARGS=()
if [ -n "$RERUN_CONFIG" ]; then
    BRIDGE_CALL_ARGS+=(--config "$RERUN_CONFIG")
fi

cleanup() {
    local status=$?
    trap - EXIT TERM INT
    for container in "$GS_NAME" "$LIDAR_NAME" "$RERUN_NAME"; do
        docker rm -f "$container" >/dev/null 2>&1 || true
    done
    if [ -n "$TOOLBOX_PID" ]; then
        kill -TERM "$TOOLBOX_PID" 2>/dev/null || true
    fi
    wait 2>/dev/null || true
    exit "$status"
}

if [ "$DETACH" -eq 0 ]; then
    trap cleanup EXIT TERM INT
fi

if [ "$RERUN" -eq 1 ]; then
    bash "$RUNTIME_DIR/rerun_bridge.sh" --name "$RERUN_NAME" \
        "${BRIDGE_CALL_ARGS[@]}" "${CALL_ARGS[@]}" &
    pids+=("$!")
fi
if [ -n "$PLY_FILE" ]; then
    bash "$RUNTIME_DIR/gsplat.sh" --name "$GS_NAME" --ply "$PLY_FILE" \
        --odom-topic "$ODOM_TOPIC" "${CALL_ARGS[@]}" &
    pids+=("$!")
fi
if [ -n "$PCD_FILE" ]; then
    bash "$RUNTIME_DIR/lidar.sh" --name "$LIDAR_NAME" --pcd "$PCD_FILE" \
        --odom-topic "${LIDAR_ODOM_TOPIC:-$ODOM_TOPIC}" \
        --local-topic "$LIDAR_LOCAL_TOPIC" \
        --global-topic "$LIDAR_GLOBAL_TOPIC" \
        "${CALL_ARGS[@]}" &
    pids+=("$!")
fi
if [ "$TOOLBOX" -eq 1 ]; then
    bash "$RUNTIME_DIR/3d_toolbox.sh" "${CALL_ARGS[@]}" &
    TOOLBOX_PID=$!
    pids+=("$TOOLBOX_PID")
fi

if [ "$DETACH" -eq 1 ]; then
    if [ "$RERUN" -eq 1 ]; then
        echo "Rerun bridge 容器: $RERUN_NAME"
    fi
    if [ -n "$PLY_FILE" ]; then
        echo "GsplatRender 容器: $GS_NAME"
    fi
    if [ -n "$PCD_FILE" ]; then
        echo "LidarRender 容器: $LIDAR_NAME"
    fi
    if [ "$TOOLBOX" -eq 1 ]; then
        echo "3D Toolbox 见上方日志路径"
    fi
    exit 0
fi

status=0
wait -n || status=$?
exit "$status"
