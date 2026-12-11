#!/bin/bash
# Smoke-test SensorSim ROS output on a real map: depth Image, CameraInfo,
# local/global point clouds and the static body->optical transform.
#
# Usage:
#   bash smoke_sensors.sh --map PATH [--backend auto|cpu|cuda] \
#       [--binary PATH] [--config PATH]
#
# Runs inside the RoboKit runtime image (ROS Noetic, tf2_ros).  Independent
# CPU/CUDA backends need no DISPLAY or Xvfb.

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
BACKEND="auto"

while [ "$#" -gt 0 ]; do
    case "$1" in
        --binary) [ "$#" -ge 2 ] || exit 2; BINARY="$2"; shift 2 ;;
        --config) [ "$#" -ge 2 ] || exit 2; CONFIG="$2"; shift 2 ;;
        --map) [ "$#" -ge 2 ] || exit 2; MAP="$2"; shift 2 ;;
        --backend) [ "$#" -ge 2 ] || exit 2; BACKEND="$2"; shift 2 ;;
        -h|--help)
            echo "用法: bash $0 --map PATH [--backend auto|cpu|cuda] [--binary PATH] [--config PATH]" >&2
            exit 0
            ;;
        *) echo "错误: 未知参数 $1" >&2; exit 2 ;;
    esac
done

[ -f "$BINARY" ] || { echo "错误: binary 不存在: $BINARY" >&2; exit 1; }
[ -f "$MAP" ] || { echo "错误: 地图不存在: $MAP" >&2; exit 1; }
[ -f "$CONFIG" ] || { echo "错误: 配置不存在: $CONFIG" >&2; exit 1; }

export ROS_MASTER_URI="http://127.0.0.1:11396"
export ROS_HOME="${ROS_HOME:-/tmp/ros_home_smoke_sensors}"
mkdir -p "$ROS_HOME"
# ROS setup.bash reads ROS_MASTER_URI unconditionally; relax -u while sourcing.
set +u
source /opt/ros/noetic/setup.bash
set -u

ROSCORE_PID=""
SERVER_PID=""
ODOM_PID=""
BRIDGE_PID=""

cleanup() {
    local pid
    for pid in "$BRIDGE_PID" "$ODOM_PID" "$SERVER_PID" "$ROSCORE_PID"; do
        [ -n "$pid" ] && kill -TERM "$pid" 2>/dev/null || true
    done
    sleep 1
    for pid in "$BRIDGE_PID" "$ODOM_PID" "$SERVER_PID" "$ROSCORE_PID"; do
        [ -n "$pid" ] && kill -KILL "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
}
trap cleanup EXIT

roscore -p 11396 >/tmp/roscore-smoke.log 2>&1 &
ROSCORE_PID=$!
sleep 5

POSE_PORT=19120
CLOUD_PORT=19121
DEPTH_PORT=19122

"$BINARY" \
    --pcd_file "$MAP" \
    --config_file "$CONFIG" \
    --host 127.0.0.1 \
    --pose_port "$POSE_PORT" \
    --cloud_port "$CLOUD_PORT" \
    --depth_port "$DEPTH_PORT" \
    --backend "$BACKEND" >/tmp/sensorsim-smoke.log 2>&1 &
SERVER_PID=$!

cat > /tmp/sensorsim-smoke-odom.py <<'PY'
import rospy
from nav_msgs.msg import Odometry

rospy.init_node("sensorsim_smoke_odom", anonymous=True)
publisher = rospy.Publisher("/super/sim/lidar_slam/odom", Odometry,
                            queue_size=10)
rate = rospy.Rate(20)
while not rospy.is_shutdown():
    message = Odometry()
    message.header.stamp = rospy.Time.now()
    message.header.frame_id = "world"
    message.child_frame_id = "base_link"
    message.pose.pose.orientation.w = 1.0
    publisher.publish(message)
    rate.sleep()
PY
/usr/bin/python3 -u /tmp/sensorsim-smoke-odom.py >/tmp/sensorsim-smoke-odom.log 2>&1 &
ODOM_PID=$!

PYTHONPATH="$ROOT/runtime:${PYTHONPATH}" /usr/bin/python3 -u \
    "$ROOT/runtime/sensor_ros_bridge.py" \
    --config_file "$CONFIG" \
    --host 127.0.0.1 \
    --pose-port "$POSE_PORT" \
    --cloud-port "$CLOUD_PORT" \
    --depth-port "$DEPTH_PORT" \
    --pcd-file "$MAP" >/tmp/sensorsim-smoke-bridge.log 2>&1 &
BRIDGE_PID=$!

wait_for_topic() {
    local topic="$1"
    local deadline=$((SECONDS + 240))
    while [ "$SECONDS" -lt "$deadline" ]; do
        if rostopic list 2>/dev/null | grep -qx "$topic"; then
            return 0
        fi
        sleep 1
    done
    echo "错误: 等待话题超时: $topic" >&2
    tail -40 /tmp/sensorsim-smoke.log >&2 || true
    tail -40 /tmp/sensorsim-smoke-bridge.log >&2 || true
    return 1
}

wait_for_topic /sensor_sim/depth/image_raw
wait_for_topic /sensor_sim/depth/camera_info
wait_for_topic /super/sim/cloud_registered
wait_for_topic /super/sim/global_pc

check_field() {
    local topic="$1"
    local field="$2"
    local expected="$3"
    local actual
    actual="$(timeout 60 rostopic echo -n1 "$topic/$field" 2>/dev/null | head -n1 | tr -d '\r"')"
    [ "$actual" = "$expected" ] || {
        echo "错误: $topic/$field = ${actual:-<empty>}，期望 $expected" >&2
        return 1
    }
}

check_field /sensor_sim/depth/image_raw encoding 32FC1
check_field /sensor_sim/depth/image_raw step 640

camera_k="$(timeout 60 rostopic echo -n1 /sensor_sim/depth/camera_info/K 2>/dev/null | tr -d '\r' | tr '\n' ' ')"
echo "$camera_k" | grep -q '80\.0' || {
    echo "错误: CameraInfo K 缺少 80.0: $camera_k" >&2
    exit 1
}

local_width="$(timeout 60 rostopic echo -n1 /super/sim/cloud_registered/width 2>/dev/null | head -n1 | tr -d '\r')"
[ -n "$local_width" ] && [ "$local_width" -gt 0 ] || {
    echo "错误: 局部点云 width 无效: ${local_width:-<empty>}" >&2
    exit 1
}

global_width="$(timeout 60 rostopic echo -n1 /super/sim/global_pc/width 2>/dev/null | head -n1 | tr -d '\r')"
[ -n "$global_width" ] && [ "$global_width" -gt 0 ] || {
    echo "错误: 全局点云 width 无效: ${global_width:-<empty>}" >&2
    exit 1
}

tf_static="$(timeout 60 rostopic echo -n1 /tf_static 2>/dev/null || true)"
echo "$tf_static" | grep -q "depth_optical" || {
    echo "错误: /tf_static 缺少 depth_optical" >&2
    exit 1
}

echo "SMOKE_OK depth=32FC1/640 local_width=$local_width global_width=$global_width tf=depth_optical"
