#!/bin/bash
# Launch the 3D Toolbox web editor (Vite dev server + built-in backend API).
#
# Usage (standalone):
#   bash scripts/runtime/run_3d_toolbox.sh [--host HOST] [--port PORT] [--log-dir DIR] [-d]
#
# run.sh starts this script on the host; it is not part of the container args.
#
# Options:
#   --host HOST    监听地址，默认 127.0.0.1
#   --port PORT    端口，默认 5173；被占用时 Vite 自动回退
#   --log-dir DIR  宿主日志目录；设置后写 3d_toolbox.log
#   -d, --detach   后台运行
#
# Env: BUN（默认 bun）

set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/run_common.sh"

HOST="127.0.0.1"
PORT="5173"
LOG_DIR=""
DETACH=0

usage() {
    cat >&2 <<'EOF'
用法: bash scripts/runtime/run_3d_toolbox.sh [选项]

选项:
  --host HOST    监听地址，默认 127.0.0.1
  --port PORT    端口，默认 5173
  --log-dir DIR  宿主日志目录；设置后写 3d_toolbox.log
  -d, --detach   后台运行
EOF
}

main() {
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
    local toolbox_dir="$ROBOKIT_ROOT/tools/3D-Toolbox"
    [ -d "$toolbox_dir" ] || die "找不到 $toolbox_dir"
    [ -d "$toolbox_dir/node_modules" ] || die "未安装依赖；先运行: cd $toolbox_dir && bun install"

    local log_file="/dev/null"
    if [ -n "$LOG_DIR" ]; then
        mkdir -p "$LOG_DIR"
        log_file="$LOG_DIR/3d_toolbox.log"
    fi

    cd "$toolbox_dir"
    if [ "$DETACH" -eq 1 ]; then
        nohup bun run dev -- --host "$HOST" --port "$PORT" >>"$log_file" 2>&1 &
        info "3D Toolbox 已后台启动: http://$HOST:$PORT (pid $!)"
        if [ "$log_file" != "/dev/null" ]; then
            echo "日志: $log_file"
        fi
        echo "停止: kill $!"
        return 0
    fi

    # 让本进程直接变成 bun，调用方 kill 这个 PID 即可停止 Vite；
    # tee 在 bun 退出后收到 EOF 自然结束。不要用 `bun | tee`：
    # 那会把 shell 留在管道里，kill 后 bun 会变成孤儿。
    if [ "$log_file" != "/dev/null" ]; then
        exec > >(tee -a "$log_file") 2>&1
    fi
    exec bun run dev -- --host "$HOST" --port "$PORT"
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
fi
