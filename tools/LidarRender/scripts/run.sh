#!/bin/bash
# 兼容入口：LidarRender 已迁移到 tools/SensorSim。
# 旧命令、默认端口、话题与 LDSM version 1 wire format 保持不变。
set -euo pipefail

SENSOR_SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../SensorSim" && pwd)"
exec bash "$SENSOR_SIM/scripts/run.sh" "$@"
