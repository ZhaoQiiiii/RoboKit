#!/bin/bash
# Headless backend smoke: starts sensor_sim_tcp without DISPLAY, sends one
# pose and verifies a depth frame and a LiDAR cloud over TCP.  No ROS needed.
#
# Usage:
#   bash smoke_backends.sh --backend auto|cpu|cuda --map PATH \
#       [--config PATH] [--binary PATH]
#
# Env: PYTHONPATH must include tools/SensorSim/runtime (set automatically).

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
BINARY="${SENSOR_SIM_BINARY:-$ROOT/build/sensor_sim_tcp}"
ROBOKIT_ROOT="$(cd "$ROOT/../.." && pwd)"
CONFIG="${SENSOR_CONFIG:-$ROBOKIT_ROOT/logs/configs/sensorsim.yaml}"
if [ ! -f "$CONFIG" ]; then
    python3 "$ROBOKIT_ROOT/scripts/lib/render_default_configs.py" \
        "$ROBOKIT_ROOT/configs/base.yaml" \
        "$ROBOKIT_ROOT/logs/configs" --tool sensorsim >/dev/null
fi
MAP=""
BACKEND=""

while [ "$#" -gt 0 ]; do
    case "$1" in
        --backend) [ "$#" -ge 2 ] || exit 2; BACKEND="$2"; shift 2 ;;
        --map) [ "$#" -ge 2 ] || exit 2; MAP="$2"; shift 2 ;;
        --config) [ "$#" -ge 2 ] || exit 2; CONFIG="$2"; shift 2 ;;
        --binary) [ "$#" -ge 2 ] || exit 2; BINARY="$2"; shift 2 ;;
        -h|--help)
            echo "用法: bash $0 --backend auto|cpu|cuda --map PATH [--config PATH] [--binary PATH]" >&2
            exit 0
            ;;
        *) echo "错误: 未知参数 $1" >&2; exit 2 ;;
    esac
done

case "$BACKEND" in
    auto|cpu|cuda) ;;
    *) echo "错误: --backend 必须是 auto/cpu/cuda: $BACKEND" >&2; exit 2 ;;
esac
[ -f "$BINARY" ] || { echo "错误: binary 不存在: $BINARY" >&2; exit 1; }
[ -f "$MAP" ] || { echo "错误: 地图不存在: $MAP" >&2; exit 1; }
[ -f "$CONFIG" ] || { echo "错误: 配置不存在: $CONFIG" >&2; exit 1; }
[ -z "${DISPLAY:-}" ] || echo "提示: smoke 不依赖 DISPLAY（当前已设置，忽略）" >&2
MODE="$(python3 "$ROOT/../../scripts/lib/sensor_backend.py" "$CONFIG" \
    --prefix SMOKE --backend "$BACKEND" \
    | sed -n 's/^SENSORSIM_MODE=//p')"
[ -n "$MODE" ] || { echo "错误: 无法读取 mode: $CONFIG" >&2; exit 1; }

LOG="$(mktemp)"
PORTS_JSON="$(python3 - <<'PY'
import json
import socket

def free():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]

print(json.dumps({"pose": free(), "cloud": free(), "depth": free()}))
PY
)"
read -r POSE_PORT CLOUD_PORT DEPTH_PORT <<<"$(python3 -c '
import json,sys
d=json.loads(sys.argv[1]); print(d["pose"], d["cloud"], d["depth"])' "$PORTS_JSON")"

SERVER_PID=""
cleanup() {
    if [ -n "$SERVER_PID" ] && kill -0 "$SERVER_PID" 2>/dev/null; then
        kill -TERM "$SERVER_PID" 2>/dev/null || true
        for _ in $(seq 1 50); do
            kill -0 "$SERVER_PID" 2>/dev/null || break
            sleep 0.1
        done
        kill -KILL "$SERVER_PID" 2>/dev/null || true
    fi
    wait 2>/dev/null || true
    rm -f "$LOG"
}
trap cleanup EXIT

env -u DISPLAY "$BINARY" \
    --pcd_file "$MAP" \
    --config_file "$CONFIG" \
    --host 127.0.0.1 \
    --pose_port "$POSE_PORT" \
    --cloud_port "$CLOUD_PORT" \
    --depth_port "$DEPTH_PORT" \
    --backend "$BACKEND" >"$LOG" 2>&1 &
SERVER_PID=$!

# A strict cuda request on a host without a usable device must exit nonzero.
if [ "$BACKEND" = "cuda" ]; then
    for _ in $(seq 1 100); do
        if ! kill -0 "$SERVER_PID" 2>/dev/null; then
            wait "$SERVER_PID" || true
            echo "SMOKE_EXPECTED_FAILURE backend=cuda" >&2
            cat "$LOG" >&2
            exit 1
        fi
        if grep -q "selected=cuda" "$LOG"; then
            break
        fi
        sleep 0.1
    done
fi

want_cloud=1
want_depth=1
[ "$MODE" = "depth" ] && want_cloud=0
[ "$MODE" = "lidar" ] && want_depth=0
ready() {
    grep -q "pose listening" "$LOG" || return 1
    [ "$want_cloud" -eq 1 ] && { grep -q "cloud listening" "$LOG" || return 1; }
    [ "$want_depth" -eq 1 ] && { grep -q "depth listening" "$LOG" || return 1; }
    return 0
}
for _ in $(seq 1 200); do
    if ready; then
        break
    fi
    if ! kill -0 "$SERVER_PID" 2>/dev/null; then
        echo "错误: server 提前退出" >&2
        cat "$LOG" >&2
        exit 1
    fi
    sleep 0.1
done

if ! ready; then
    echo "错误: 等待监听端口超时 (mode=$MODE)" >&2
    cat "$LOG" >&2
    exit 1
fi

PYTHONPATH="$ROOT/runtime:${PYTHONPATH:-}" python3 - "$POSE_PORT" "$CLOUD_PORT" \
    "$DEPTH_PORT" "$BACKEND" "$MODE" <<'PY'
import socket
import sys
import time

from sensor_protocol import encode_pose_header, receive_message
from tcp_protocol import encode_message

pose_port, cloud_port, depth_port = (int(sys.argv[1]), int(sys.argv[2]),
                                     int(sys.argv[3]))
backend, mode = sys.argv[4], sys.argv[5]
want_cloud = mode != "depth"
want_depth = mode != "lidar"

pose = socket.create_connection(("127.0.0.1", pose_port), timeout=10)
cloud = socket.create_connection(("127.0.0.1", cloud_port), timeout=10) \
    if want_cloud else None
depth = socket.create_connection(("127.0.0.1", depth_port), timeout=10) \
    if want_depth else None
if cloud:
    cloud.settimeout(15)
if depth:
    depth.settimeout(15)
time.sleep(0.2)
pose.sendall(encode_message(encode_pose_header(
    seq=1, position=[0.0, 0.0, 0.0], orientation_xyzw=[0.0, 0.0, 0.0, 1.0],
    stamp_sec=1, stamp_nsec=0, world_frame="world",
    body_frame="base_link")))

parts = []
if depth:
    depth_header, depth_payload = receive_message(depth)
    assert depth_header["type"] == "depth", depth_header
    assert depth_header["width"] == 160 and depth_header["height"] == 96, depth_header
    assert len(depth_payload) == 160 * 96 * 4, len(depth_payload)
    parts.append("depth=%dx%d" % (depth_header["width"], depth_header["height"]))
if cloud:
    cloud_header, cloud_payload = receive_message(cloud)
    assert cloud_header["type"] == "cloud", cloud_header
    assert cloud_header["point_count"] > 0, cloud_header
    assert len(cloud_payload) == cloud_header["point_count"] * 16, cloud_header
    parts.append("cloud_points=%d" % cloud_header["point_count"])
print("SMOKE_FRAMES mode=%s %s" % (mode, " ".join(parts)))
PY

SELECTED="$(grep -o 'selected=[a-z]*' "$LOG" | tail -1 | cut -d= -f2)"
case "$BACKEND" in
    cpu) [ "$SELECTED" = "cpu" ] || { echo "错误: requested cpu but selected=$SELECTED" >&2; exit 1; } ;;
    cuda) [ "$SELECTED" = "cuda" ] || { echo "错误: requested cuda but selected=$SELECTED" >&2; exit 1; } ;;
    auto) [ -n "$SELECTED" ] || { echo "错误: 日志缺少 selected_backend" >&2; exit 1; } ;;
esac
echo "SMOKE_OK backend=$BACKEND selected=$SELECTED"
