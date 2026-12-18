#!/bin/bash
# 构建统一镜像 robokit:latest（含 GsplatRender 与 SensorSim）。
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$ROOT/../../scripts/build.sh" "$@"
