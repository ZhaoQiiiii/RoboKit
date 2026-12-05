#!/bin/bash
# RoboKit launcher: reads one YAML config, asks each runtime launcher for its
# docker arguments, and starts ONE robokit:latest container. The 3D Toolbox
# stays on the host and is started separately.
#
# Usage:
#   bash scripts/run.sh --config FILE
#
# 配置字段见 configs/robokit.example.yaml。相对路径按配置文件所在目录解析。
# tools 缺省为 [gsplat, lidar, rerun]；容器名取自 name（默认 robokit）。
#
# 环境变量:
#   IMAGE          镜像名，默认 robokit:latest
#   ROS_MASTER_URI 设置时透传给容器

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${IMAGE:-robokit:latest}"
TOOLBOX_PID=""

source "$ROOT/scripts/runtime/run_common.sh"
source "$ROOT/scripts/runtime/run_gsplat.sh"
source "$ROOT/scripts/runtime/run_lidar.sh"
source "$ROOT/scripts/runtime/run_rerun_bridge.sh"

usage() {
    cat >&2 <<'EOF'
用法: bash scripts/run.sh --config FILE [覆盖参数]

覆盖参数（优先于 YAML）:
  --name NAME              容器名
  --log-dir DIR            宿主日志目录
  --ply PATH               GsplatRender 场景（相对当前目录）
  --pcd PATH               LidarRender 点云（相对当前目录）
  --odom-topic TOPIC       LidarRender 与 Rerun 的 odom 话题
  --camera-odom-topic TOPIC  GsplatRender 的 odom 话题
  --recording-id ID        Rerun recording id
  --app ID                 Rerun application id

配置字段:
  name               容器名，默认 robokit
  detach             是否后台运行，默认 false
  toolbox            是否在宿主机同时启动 3D Toolbox，默认 false
  tools              要启动的工具，默认 [gsplat, lidar, rerun]
  log_dir            宿主日志目录（可选）
  gsplat.ply         PLY 场景（启用 gsplat 时必填）
  gsplat.odom_topic  odom 话题（可选）
  lidar.pcd          PCD 或点云 PLY（启用 lidar 时必填）
  lidar.*            odom_topic / local_topic / global_topic / use_xvfb
  rerun.*            配置名或路径，以及对应话题/频率覆盖值

相对路径按配置文件所在目录解析。示例见 configs/robokit.example.yaml。
EOF
}

main() {
    local config_file=""
    local arg_name="" arg_log_dir="" arg_ply="" arg_pcd=""
    local arg_odom="" arg_camera_odom="" arg_recording_id="" arg_app=""
    while [ "$#" -gt 0 ]; do
        case "$1" in
            --config)
                [ "$#" -ge 2 ] || { echo "错误: --config 需要参数" >&2; exit 2; }
                config_file="$2"
                shift 2
                ;;
            --name)
                [ "$#" -ge 2 ] || { echo "错误: --name 需要参数" >&2; exit 2; }
                arg_name="$2"
                shift 2
                ;;
            --log-dir)
                [ "$#" -ge 2 ] || { echo "错误: --log-dir 需要参数" >&2; exit 2; }
                arg_log_dir="$2"
                shift 2
                ;;
            --ply)
                [ "$#" -ge 2 ] || { echo "错误: --ply 需要参数" >&2; exit 2; }
                arg_ply="$2"
                shift 2
                ;;
            --pcd)
                [ "$#" -ge 2 ] || { echo "错误: --pcd 需要参数" >&2; exit 2; }
                arg_pcd="$2"
                shift 2
                ;;
            --odom-topic)
                [ "$#" -ge 2 ] || { echo "错误: --odom-topic 需要参数" >&2; exit 2; }
                arg_odom="$2"
                shift 2
                ;;
            --camera-odom-topic)
                [ "$#" -ge 2 ] || { echo "错误: --camera-odom-topic 需要参数" >&2; exit 2; }
                arg_camera_odom="$2"
                shift 2
                ;;
            --recording-id)
                [ "$#" -ge 2 ] || { echo "错误: --recording-id 需要参数" >&2; exit 2; }
                arg_recording_id="$2"
                shift 2
                ;;
            --app)
                [ "$#" -ge 2 ] || { echo "错误: --app 需要参数" >&2; exit 2; }
                arg_app="$2"
                shift 2
                ;;
            -h|--help)
                usage
                exit 0
                ;;
            *)
                echo "错误: 未知参数 $1（只接受 --config 及覆盖参数）" >&2
                usage
                exit 2
                ;;
        esac
    done

    [ -n "$config_file" ] || { usage; exit 2; }
    [ -f "$config_file" ] || { echo "错误: 配置文件不存在: $config_file" >&2; exit 2; }

    local config_out
    if ! config_out="$(python3 "$ROOT/scripts/lib/read_config.py" "$config_file")"; then
        exit 2
    fi
    eval "$config_out"

    # 命令行覆盖在 YAML 之后应用，read_config 的 unset 不会影响它们。
    if [ -n "$arg_ply" ]; then
        CFG_GS_PLY="$(realpath "$arg_ply")"
    fi
    if [ -n "$arg_pcd" ]; then
        CFG_LIDAR_PCD="$(realpath "$arg_pcd")"
    fi
    if [ -n "$arg_odom" ]; then
        CFG_LIDAR_ODOM_TOPIC="$arg_odom"
        export ROBOKIT_RERUN_ODOM_TOPIC="$arg_odom"
    fi
    if [ -n "$arg_camera_odom" ]; then
        CFG_GS_ODOM_TOPIC="$arg_camera_odom"
    fi
    if [ -n "$arg_recording_id" ]; then
        export ROBOKIT_RERUN_RECORDING_ID="$arg_recording_id"
    fi
    if [ -n "$arg_app" ]; then
        export ROBOKIT_RERUN_APP="$arg_app"
    fi

    NAME="${arg_name:-$CFG_NAME}"
    local detach="$CFG_DETACH"
    local toolbox="$CFG_TOOLBOX"
    LOG_DIR="${arg_log_dir:-$CFG_LOG_DIR}"

    local run_gs=0 run_lidar=0 run_rerun=0 tool
    for tool in "${CFG_TOOLS[@]}"; do
        case "$tool" in
            gsplat) run_gs=1 ;;
            lidar) run_lidar=1 ;;
            rerun) run_rerun=1 ;;
        esac
    done

    local ply_file="" pcd_file=""
    if [ "$run_gs" -eq 1 ]; then
        ply_file="$CFG_GS_PLY"
        [ -f "$ply_file" ] || die "PLY 文件不存在: $ply_file"
    fi
    if [ "$run_lidar" -eq 1 ]; then
        pcd_file="$CFG_LIDAR_PCD"
        [ -f "$pcd_file" ] || die "PCD 文件不存在: $pcd_file"
    fi

    local odom_topic="${CFG_GS_ODOM_TOPIC:-/super/sim/lidar_slam/odom}"
    local lidar_odom="${CFG_LIDAR_ODOM_TOPIC:-/super/sim/lidar_slam/odom}"
    local lidar_local="${CFG_LIDAR_LOCAL_TOPIC:-/super/sim/cloud_registered}"
    local lidar_global="${CFG_LIDAR_GLOBAL_TOPIC:-/super/sim/global_pc}"

    local -a toolbox_args=()
    if [ -n "$LOG_DIR" ]; then
        toolbox_args+=(--log-dir "$LOG_DIR")
    fi

    # 3D Toolbox 在宿主机运行；只有渲染器或 Rerun 需要容器。
    if [ "$run_gs" -eq 0 ] && [ "$run_lidar" -eq 0 ] && [ "$run_rerun" -eq 0 ]; then
        if [ "$detach" -eq 1 ]; then
            exec bash "$ROOT/scripts/runtime/run_3d_toolbox.sh" "${toolbox_args[@]}" -d
        fi
        exec bash "$ROOT/scripts/runtime/run_3d_toolbox.sh" "${toolbox_args[@]}"
    fi

    command -v docker >/dev/null 2>&1 || die "没有可用的 docker"
    docker info >/dev/null 2>&1 || die "docker daemon 不可用"
    docker image inspect "$IMAGE" >/dev/null 2>&1 || {
        echo "错误: 镜像不存在: $IMAGE" >&2
        echo "先运行: bash $ROOT/scripts/build.sh" >&2
        exit 1
    }

    # 所有校验与端口预留都在启动进程之前完成。
    RERUN_ARGS=()
    GS_ARGS=()
    LIDAR_ARGS=()
    if [ "$run_rerun" -eq 1 ]; then
        rerun_prepare_args "${ROBOKIT_RERUN_CONFIG:-}" || die "Rerun 配置或 19084 端口不可用"
    fi
    if [ "$run_gs" -eq 1 ]; then
        gsplat_prepare_args "$(realpath "$ply_file")" "$odom_topic" 0
    fi
    if [ "$run_lidar" -eq 1 ]; then
        local use_xvfb="$CFG_LIDAR_USE_XVFB"
        if [ -z "${DISPLAY:-}" ]; then
            use_xvfb=1
        fi
        lidar_prepare_args "$(realpath "$pcd_file")" "$lidar_odom" "$lidar_local" \
            "$lidar_global" "$use_xvfb" 0
    fi

    common_container_args
    log_mount_args

    local -a args=(--rm "${COMMON_ARGS[@]}" "${LOG_ARGS[@]}")
    if [ "$run_gs" -eq 1 ] || [ "$run_lidar" -eq 1 ]; then
        args+=(--gpus all)
    fi
    args+=("${RERUN_ARGS[@]}" "${GS_ARGS[@]}" "${LIDAR_ARGS[@]}" --name "$NAME" "$IMAGE")
    if [ "$run_gs" -eq 1 ] && [ "$run_lidar" -eq 1 ]; then
        args+=(both /data/scene.ply /data/scene.pcd)
    elif [ "$run_gs" -eq 1 ]; then
        args+=(gsplat /data/scene.ply)
    elif [ "$run_lidar" -eq 1 ]; then
        args+=(lidar /data/scene.pcd)
    else
        args+=(rerun)
    fi

    if [ "$detach" -eq 1 ]; then
        docker run -d "${args[@]}"
        robokit_hold_reservations "$NAME"
        # 容器起来后再启动宿主 Toolbox；容器启动失败时不会留下孤儿进程。
        if [ "$toolbox" -eq 1 ]; then
            bash "$ROOT/scripts/runtime/run_3d_toolbox.sh" "${toolbox_args[@]}" -d \
                || echo "警告: 3D Toolbox 启动失败" >&2
        fi
        echo "RoboKit 容器: $NAME"
        echo "查看日志: docker logs -f $NAME"
        echo "停止: docker stop $NAME"
        exit 0
    fi

    cleanup() {
        local status=$?
        trap - EXIT TERM INT
        if [ -n "${TOOLBOX_PID:-}" ]; then
            kill -TERM "$TOOLBOX_PID" 2>/dev/null || true
        fi
        wait 2>/dev/null || true
        exit "$status"
    }
    trap cleanup EXIT TERM INT

    if [ "$toolbox" -eq 1 ]; then
        bash "$ROOT/scripts/runtime/run_3d_toolbox.sh" "${toolbox_args[@]}" &
        TOOLBOX_PID=$!
    fi

    docker run "${args[@]}"
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
fi
