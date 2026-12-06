#!/bin/bash
# 兼容入口：LidarRender 已迁移到 tools/SensorSim。
set -euo pipefail

SENSOR_SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../SensorSim" && pwd)"
exec bash "$SENSOR_SIM/scripts/build.sh" "$@"
