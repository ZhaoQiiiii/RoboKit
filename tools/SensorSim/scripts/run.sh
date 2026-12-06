#!/bin/bash
# 运行 legacy LiDAR 容器（SensorSim lidar 模式）：同一容器内启动 TCP renderer + ROS 1 bridge。
#
# 用法:
#   bash scripts/run.sh [选项] <pcd_file>
#
# 环境变量:
#   IMAGE          镜像名，默认 robokit:latest
#   ROS_MASTER_URI 设置时透传给容器
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROBOKIT_REPO_ROOT="$(cd "$ROOT/../.." && pwd)"
# shellcheck source=../../scripts/runtime/run_common.sh
source "$ROBOKIT_REPO_ROOT/scripts/runtime/run_common.sh"
IMAGE="${IMAGE:-robokit:latest}"
NAME="${NAME:-lidar-render}"
HOST="127.0.0.1"
POSE_PORT="19082"
CLOUD_PORT="19083"
PORTS_EXPLICIT=0
ODOM_TOPIC="/super/sim/lidar_slam/odom"
LOCAL_TOPIC="/super/sim/cloud_registered"
GLOBAL_TOPIC="/super/sim/global_pc"
FRAME_ID="world"
PARAMS_FILE=""
PCD_FILE=""
SENSOR_CONFIG=""
DETACH=0
USE_XVFB=0
NAME_GIVEN=0
BACKEND=""
CUDA_DEVICE=""

usage() {
    cat >&2 <<'EOF'
用法: bash scripts/run.sh [选项] <pcd_file>
      bash scripts/run.sh --sensor-config FILE [选项] <pcd_file>

选项:
  --name NAME               容器名，默认 lidar-render（传感器模式默认 robokit-sensorsim）
  --sensor-config FILE      使用 SensorSim v2（深度/双传感器）；FILE 为传感器 YAML
  --params FILE             参数 YAML（宿主路径），覆盖镜像内 config/params.yaml
  --host ADDR               renderer 绑定地址，也是 bridge 连接地址，默认 127.0.0.1
  --pose-port PORT          默认 19082（传感器模式不适用）
  --cloud-port PORT         默认 19083（传感器模式不适用）
  --odom-topic T            bridge 订阅的 odom 话题，默认 /super/sim/lidar_slam/odom
  --local-cloud-topic T     局部点云话题，默认 /super/sim/cloud_registered
  --global-cloud-topic T    全局点云话题，默认 /super/sim/global_pc
  --frame-id FRAME          点云 frame_id，默认 world
  --use-xvfb                兼容参数；独立后端不再需要 Xvfb
  --backend VALUE           auto/cuda/cpu（高于 YAML，默认 auto）
  --cuda-device ID          非负整数，默认 0
  -d, --detach              后台运行；默认前台运行且退出后删除容器
  -h, --help

示例:
  bash scripts/run.sh /path/scene.pcd
  bash scripts/run.sh --sensor-config logs/configs/sensorsim.yaml /path/scene.pcd
  bash scripts/run.sh --detach --params /path/params.yaml /path/scene.pcd
  bash scripts/run.sh --use-xvfb /path/scene.pcd
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --name)
            [ "$#" -ge 2 ] || { echo "错误: --name 需要参数" >&2; exit 2; }
            NAME="$2"
            NAME_GIVEN=1
            shift 2
            ;;
        --sensor-config)
            [ "$#" -ge 2 ] || { echo "错误: --sensor-config 需要参数" >&2; exit 2; }
            SENSOR_CONFIG="$2"
            shift 2
            ;;
        --params)
            [ "$#" -ge 2 ] || { echo "错误: --params 需要参数" >&2; exit 2; }
            PARAMS_FILE="$2"
            shift 2
            ;;
        --host)
            [ "$#" -ge 2 ] || { echo "错误: --host 需要参数" >&2; exit 2; }
            HOST="$2"
            shift 2
            ;;
        --pose-port)
            [ "$#" -ge 2 ] || { echo "错误: --pose-port 需要参数" >&2; exit 2; }
            POSE_PORT="$2"
            PORTS_EXPLICIT=1
            shift 2
            ;;
        --cloud-port)
            [ "$#" -ge 2 ] || { echo "错误: --cloud-port 需要参数" >&2; exit 2; }
            CLOUD_PORT="$2"
            PORTS_EXPLICIT=1
            shift 2
            ;;
        --odom-topic)
            [ "$#" -ge 2 ] || { echo "错误: --odom-topic 需要参数" >&2; exit 2; }
            ODOM_TOPIC="$2"
            shift 2
            ;;
        --local-cloud-topic)
            [ "$#" -ge 2 ] || { echo "错误: --local-cloud-topic 需要参数" >&2; exit 2; }
            LOCAL_TOPIC="$2"
            shift 2
            ;;
        --global-cloud-topic)
            [ "$#" -ge 2 ] || { echo "错误: --global-cloud-topic 需要参数" >&2; exit 2; }
            GLOBAL_TOPIC="$2"
            shift 2
            ;;
        --frame-id)
            [ "$#" -ge 2 ] || { echo "错误: --frame-id 需要参数" >&2; exit 2; }
            FRAME_ID="$2"
            shift 2
            ;;
        --use-xvfb)
            USE_XVFB=1
            shift
            ;;
        --backend)
            [ "$#" -ge 2 ] || { echo "错误: --backend 需要参数" >&2; exit 2; }
            BACKEND="$2"
            shift 2
            ;;
        --cuda-device)
            [ "$#" -ge 2 ] || { echo "错误: --cuda-device 需要参数" >&2; exit 2; }
            CUDA_DEVICE="$2"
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
        -*)
            echo "错误: 未知选项 $1" >&2
            usage
            exit 2
            ;;
        *)
            PCD_FILE="$1"
            shift
            break
            ;;
    esac
done

if [ -z "$PCD_FILE" ]; then
    usage
    exit 2
fi
[ -f "$PCD_FILE" ] || { echo "错误: PCD 文件不存在: $PCD_FILE" >&2; exit 1; }
PCD_ABS="$(realpath "$PCD_FILE")"

if [ -n "$SENSOR_CONFIG" ]; then
    [ -f "$SENSOR_CONFIG" ] || { echo "错误: 传感器配置不存在: $SENSOR_CONFIG" >&2; exit 1; }
    [ -z "$PARAMS_FILE" ] || { echo "错误: --params 不适用于 --sensor-config" >&2; exit 2; }
    [ "$PORTS_EXPLICIT" -eq 0 ] || { echo "错误: --pose-port/--cloud-port 不适用于 --sensor-config" >&2; exit 2; }
    [ "$FRAME_ID" = "world" ] || { echo "错误: --frame-id 不适用于 --sensor-config" >&2; exit 2; }
    [ "$HOST" = "127.0.0.1" ] || { echo "错误: --host 不适用于 --sensor-config" >&2; exit 2; }
    sensor_args=(--pcd "$PCD_ABS" --config "$(realpath "$SENSOR_CONFIG")"
                 --odom-topic "$ODOM_TOPIC"
                 --local-topic "$LOCAL_TOPIC"
                 --global-topic "$GLOBAL_TOPIC")
    [ "$NAME_GIVEN" -eq 1 ] && sensor_args+=(--name "$NAME")
    [ "$USE_XVFB" -eq 1 ] && sensor_args+=(--use-xvfb)
    [ "$DETACH" -eq 1 ] && sensor_args+=(--detach)
    [ -n "$BACKEND" ] && sensor_args+=(--backend "$BACKEND")
    [ -n "$CUDA_DEVICE" ] && sensor_args+=(--cuda-device "$CUDA_DEVICE")
    exec bash "$ROBOKIT_REPO_ROOT/scripts/runtime/run_sensorsim.sh" "${sensor_args[@]}"
fi

PARAMS_ABS=""
if [ -n "$PARAMS_FILE" ]; then
    [ -f "$PARAMS_FILE" ] || { echo "错误: 参数文件不存在: $PARAMS_FILE" >&2; exit 1; }
    PARAMS_ABS="$(realpath "$PARAMS_FILE")"
fi

command -v docker >/dev/null 2>&1 || { echo "错误: 没有可用的 docker" >&2; exit 1; }
docker image inspect "$IMAGE" >/dev/null 2>&1 || {
    echo "错误: 镜像不存在: $IMAGE" >&2
    echo "先运行: bash $ROOT/scripts/build.sh" >&2
    exit 1
}
if docker container inspect "$NAME" >/dev/null 2>&1; then
    echo "错误: 容器名已存在: $NAME" >&2
    echo "先运行: bash $ROOT/scripts/stop.sh $NAME" >&2
    exit 1
fi
# Resolve the legacy backend from the host config (same priority parser as
# the SensorSim entry) and decide whether this container needs a GPU.
LEGACY_CONFIG="$PARAMS_ABS"
if [ -z "$LEGACY_CONFIG" ]; then
    python3 "$ROBOKIT_REPO_ROOT/scripts/lib/render_default_configs.py" \
        "$ROBOKIT_REPO_ROOT/configs/base.yaml" \
        "$ROBOKIT_REPO_ROOT/logs/configs" --tool sensorsim >/dev/null \
        || { echo "错误: 无法从 configs/base.yaml 生成 sensorsim 配置" >&2; exit 1; }
    LEGACY_CONFIG="$ROBOKIT_REPO_ROOT/logs/configs/sensorsim.yaml"
fi
if [ -n "$LEGACY_CONFIG" ]; then
    sensor_backend_resolve LIDAR "$LEGACY_CONFIG" "$BACKEND" "$CUDA_DEVICE"
else
    case "${BACKEND:-auto}" in
        cpu) LIDAR_BACKEND=cpu; LIDAR_NEEDS_GPU=0 ;;
        cuda) LIDAR_BACKEND=cuda; LIDAR_NEEDS_GPU=1 ;;
        auto|"") LIDAR_BACKEND=auto; LIDAR_NEEDS_GPU=1 ;;
        *) echo "错误: --backend 必须是 auto/cuda/cpu: $BACKEND" >&2; exit 2 ;;
    esac
    LIDAR_CUDA_DEVICE="${CUDA_DEVICE:-0}"
fi
local_gpu_flags=()
allow_retry=0
if [ "$LIDAR_NEEDS_GPU" -eq 1 ]; then
    probe_status=0
    gpu_probe_image "$LIDAR_CUDA_DEVICE" || probe_status=$?
    if [ "$probe_status" -eq 0 ]; then
        local_gpu_flags=(--gpus all)
        [ "$LIDAR_BACKEND" = "auto" ] && allow_retry=1
    elif [ "$LIDAR_BACKEND" = "cuda" ]; then
        echo "错误: CUDA 后端不可用（probe 退出码 $probe_status）" >&2
        exit 1
    else
        echo "==> [backend] 无可用 GPU；auto 以无 GPU 容器启动"
        local_gpu_flags=(--runtime=runc -e NVIDIA_VISIBLE_DEVICES=void)
    fi
else
    local_gpu_flags=(--runtime=runc -e NVIDIA_VISIBLE_DEVICES=void)
fi
if command -v xhost >/dev/null 2>&1; then
    xhost +local: >/dev/null 2>&1 || true
fi

# 端口是 renderer ↔ bridge 的内部通道：显式端口被占用则失败，默认端口被占用则自动顺延。
if [ "$PORTS_EXPLICIT" -eq 1 ]; then
    robokit_reserve_ports "$POSE_PORT" "$CLOUD_PORT" || {
        echo "错误: 端口 $POSE_PORT/$CLOUD_PORT 不可用；请换用 --pose-port/--cloud-port" >&2
        exit 1
    }
else
    robokit_reserve_auto 19082 2 || {
        echo "错误: 19082 附近没有可用的 renderer 端口" >&2
        exit 1
    }
fi
POSE_PORT="${ROBOKIT_PORTS[0]}"
CLOUD_PORT="${ROBOKIT_PORTS[1]}"
echo "[ports] lidar pose=$POSE_PORT cloud=$CLOUD_PORT"

DOCKER_ARGS=(run --net=host)
if [ "$DETACH" -eq 1 ]; then
    DOCKER_ARGS+=(-d --name "$NAME")
else
    DOCKER_ARGS+=(--rm --name "$NAME")
fi

DOCKER_ARGS+=(
    -e "DISPLAY=${DISPLAY:-}"
    -e "QT_X11_NO_MITSHM=1"
    -e "NVIDIA_DRIVER_CAPABILITIES=all"
    -e "LIDAR_HOST=$HOST"
    -e "LIDAR_POSE_PORT=$POSE_PORT"
    -e "LIDAR_CLOUD_PORT=$CLOUD_PORT"
    -e "LIDAR_ODOM_TOPIC=$ODOM_TOPIC"
    -e "LIDAR_LOCAL_TOPIC=$LOCAL_TOPIC"
    -e "LIDAR_GLOBAL_TOPIC=$GLOBAL_TOPIC"
    -e "LIDAR_FRAME_ID=$FRAME_ID"
    -e "LIDAR_USE_XVFB=$USE_XVFB"
    -e "LIDAR_BACKEND=$LIDAR_BACKEND"
    -e "LIDAR_CUDA_DEVICE=$LIDAR_CUDA_DEVICE"
)
if [ -n "${ROS_MASTER_URI:-}" ]; then
    DOCKER_ARGS+=(-e "ROS_MASTER_URI=$ROS_MASTER_URI")
fi

DOCKER_ARGS+=(
    -v "/tmp/.X11-unix:/tmp/.X11-unix:rw"
    -v "$PCD_ABS:/data/scene.pcd:ro"
    -v "$ROOT/runtime:/opt/lidar-render/runtime:ro"
    -v "$ROOT/config:/opt/lidar-render/config:ro"
    -v "$ROBOKIT_REPO_ROOT/docker/entrypoint.sh:/opt/robokit/docker/entrypoint.sh:ro"
)
if [ -n "$PARAMS_ABS" ]; then
    DOCKER_ARGS+=(
        -e "LIDAR_CONFIG=/opt/lidar-render/config/params.yaml"
        -v "$PARAMS_ABS:/opt/lidar-render/config/params.yaml:ro"
    )
fi

if [ "$USE_XVFB" -eq 1 ]; then
    echo "提示: 使用 xvfb-run 软件渲染，性能会明显低于宿主 X11" >&2
fi

DOCKER_ARGS+=("$IMAGE" lidar /data/scene.pcd)
DOCKER_ARGS=(run "${local_gpu_flags[@]}" "${DOCKER_ARGS[@]:1}")
gpu_count="${#local_gpu_flags[@]}"
FALLBACK_DOCKER_ARGS=(run --runtime=runc -e NVIDIA_VISIBLE_DEVICES=void
    "${DOCKER_ARGS[@]:$((1 + gpu_count))}")
run_docker_with_fallback "$allow_retry" "${DOCKER_ARGS[@]}"

if [ "$DETACH" -eq 1 ]; then
    robokit_hold_reservations "$NAME"
    echo "容器已在后台启动: $NAME"
    echo "查看日志: docker logs -f $NAME"
    echo "停止: bash $ROOT/scripts/stop.sh $NAME"
fi
