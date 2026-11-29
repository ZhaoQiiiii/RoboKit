#!/bin/bash
# Launch the 3D Toolbox web editor (Vite dev server + built-in backend API).
#
# Usage:
#   bash scripts/runtime/3d_toolbox.sh [--host HOST] [--port PORT] [--log-dir DIR] [-d]
#
# Options:
#   --host HOST    监听地址，默认 127.0.0.1
#   --port PORT    端口，默认 5173；被占用时 Vite 自动回退
#   --log-dir DIR  宿主日志目录；设置后写 3d_toolbox.log
#   -d, --detach   后台运行
#
# Env: BUN（默认 bun）

set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"

HOST="127.0.0.1"
PORT="5173"
LOG_DIR=""
DETACH=0

usage() {
    cat >&2 <<'EOF'
用法: bash scripts/runtime/3d_toolbox.sh [选项]

选项:
  --host HOST    监听地址，默认 127.0.0.1
  --port PORT    端口，默认 5173
  --log-dir DIR  宿主日志目录；设置后写 3d_toolbox.log
  -d, --detach   后台运行
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --host)
            [ "$#" -ge 2 ] || die "--host 需要参数"
            HOST="$2"
            shift 2
            ;;
        --port)
            [ "$#" -ge 2 ] || die "--port 需要参数"
            PORT="$2"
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

command -v bun >/dev/null 2>&1 || die "没有找到 bun；先安装 bun 并运行 bun install"
TOOLBOX_DIR="$ROBOKIT_ROOT/tools/3D-Toolbox"
[ -d "$TOOLBOX_DIR" ] || die "找不到 $TOOLBOX_DIR"
[ -d "$TOOLBOX_DIR/node_modules" ] || die "未安装依赖；先运行: cd $TOOLBOX_DIR && bun install"

if [ -n "$LOG_DIR" ]; then
    mkdir -p "$LOG_DIR"
    LOG_FILE="$LOG_DIR/3d_toolbox.log"
else
    LOG_FILE="/dev/null"
fi

cd "$TOOLBOX_DIR"
if [ "$DETACH" -eq 1 ]; then
    nohup bun run dev -- --host "$HOST" --port "$PORT" >>"$LOG_FILE" 2>&1 &
    info "3D Toolbox 已后台启动: http://$HOST:$PORT (pid $!)"
    [ "$LOG_FILE" != "/dev/null" ] && echo "日志: $LOG_FILE"
    echo "停止: kill $!"
elif [ "$LOG_FILE" != "/dev/null" ]; then
    bun run dev -- --host "$HOST" --port "$PORT" 2>&1 | tee -a "$LOG_FILE"
else
    exec bun run dev -- --host "$HOST" --port "$PORT"
fi
