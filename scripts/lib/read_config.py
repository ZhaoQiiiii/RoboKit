#!/usr/bin/env python3
"""Read a RoboKit run config and emit shell-safe assignments.

`scripts/run.sh` sources the output of this script with `eval`; every value is
quoted with shlex.quote. Relative paths resolve against the config file's
directory. Missing required inputs for an enabled tool are errors.
"""

import os
import shlex
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sensor_backend import parse_backend, parse_device  # noqa: E402

try:
    import yaml
except ImportError:  # pragma: no cover - environment check
    sys.exit("错误: 缺少 PyYAML；请安装 python3-yaml 或 pip install pyyaml")

ALLOWED_TOOLS = ("gsplat", "lidar", "rerun", "sensorsim")
DEFAULT_TOOLS = ["gsplat", "lidar", "rerun"]


def fail(message):
    print("错误: %s" % message, file=sys.stderr)
    sys.exit(2)


def section(data, name):
    value = data.get(name)
    if value is None:
        return {}
    if not isinstance(value, dict):
        fail("%s 必须是映射" % name)
    return value


def text(value, field, required=False):
    if value is None:
        value = ""
    if not isinstance(value, str):
        fail("%s 必须是字符串" % field)
    if required and not value:
        fail("缺少必填字段: %s" % field)
    return value


def flag(value, field):
    if value is None:
        return False
    if not isinstance(value, bool):
        fail("%s 必须是 true/false" % field)
    return value


def number(value, field):
    if value is None:
        return ""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        fail("%s 必须是数字" % field)
    return str(value)


def items(value, field):
    if value is None:
        return []
    if isinstance(value, str):
        return [value]
    if not isinstance(value, list) or not all(isinstance(v, str) for v in value):
        fail("%s 必须是字符串列表" % field)
    return value


def resolve_path(value, base):
    if not value:
        return ""
    return value if os.path.isabs(value) else os.path.normpath(os.path.join(base, value))


def resolve_rerun_config(value, base):
    """Existing files become host paths; bare names stay image profiles."""
    if not value:
        return ""
    resolved = resolve_path(value, base)
    if os.path.isfile(resolved):
        return resolved
    if os.path.isabs(value) or "/" in value or value.startswith("."):
        return resolved
    return value


def load_sensor_mode(path):
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except OSError as error:
        fail("无法读取 sensorsim.config %s: %s" % (path, error))
    except yaml.YAMLError as error:
        fail("sensorsim.config 不是合法 YAML: %s" % error)
    if not isinstance(data, dict):
        fail("sensorsim.config 顶层必须是映射")
    mode = data.get("mode")
    if mode not in ("lidar", "depth", "both"):
        fail("sensorsim.config mode 必须是 lidar/depth/both: %r" % (mode,))
    return mode


def backend_value(value, field):
    if value is None:
        return ""
    return parse_backend(value, field)


def device_value(value, field):
    if value is None:
        return ""
    return str(parse_device(value, field))


def emit(name, value):
    print("%s=%s" % (name, shlex.quote(value)))


def emit_list(name, values):
    print("%s=(%s)" % (name, " ".join(shlex.quote(v) for v in values)))


def main():
    if len(sys.argv) != 2:
        fail("用法: read_config.py CONFIG.yaml")
    path = os.path.abspath(sys.argv[1])
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except OSError as error:
        fail("无法读取配置 %s: %s" % (path, error))
    except yaml.YAMLError as error:
        fail("配置不是合法 YAML: %s" % error)
    if data is None:
        data = {}
    if not isinstance(data, dict):
        fail("配置顶层必须是映射")
    base = os.path.dirname(path)

    tools_raw = data.get("tools", DEFAULT_TOOLS)
    tools = items(tools_raw, "tools")
    unknown = [t for t in tools if t not in ALLOWED_TOOLS]
    if unknown:
        fail("未知工具: %s（可选: %s）" % (", ".join(unknown), ", ".join(ALLOWED_TOOLS)))
    if not tools and not flag(data.get("toolbox"), "toolbox"):
        fail("tools 为空且 toolbox 未开启，没有可启动的工具")

    gsplat = section(data, "gsplat")
    lidar = section(data, "lidar")
    rerun = section(data, "rerun")
    sensorsim = section(data, "sensorsim")

    gs_ply = text(gsplat.get("ply"), "gsplat.ply", required="gsplat" in tools)
    gs_config = text(gsplat.get("config"), "gsplat.config")
    gs_odom = text(gsplat.get("odom_topic"), "gsplat.odom_topic")
    ld_pcd = text(lidar.get("pcd"), "lidar.pcd", required="lidar" in tools)
    ld_config = text(lidar.get("config"), "lidar.config")
    ld_odom = text(lidar.get("odom_topic"), "lidar.odom_topic")
    ld_local = text(lidar.get("local_topic"), "lidar.local_topic")
    ld_global = text(lidar.get("global_topic"), "lidar.global_topic")
    ld_backend = backend_value(lidar.get("backend"), "lidar.backend")
    ld_device = device_value(lidar.get("cuda_device"), "lidar.cuda_device")

    sm_pcd = text(sensorsim.get("pcd"), "sensorsim.pcd",
                  required="sensorsim" in tools)
    sm_config = text(sensorsim.get("config"), "sensorsim.config",
                     required="sensorsim" in tools)
    sm_config_path = resolve_path(sm_config, base)
    sm_backend = backend_value(sensorsim.get("backend"), "sensorsim.backend")
    sm_device = device_value(sensorsim.get("cuda_device"),
                             "sensorsim.cuda_device")
    sm_mode = ""
    if "sensorsim" in tools:
        sm_mode = load_sensor_mode(sm_config_path)
        if "lidar" in tools and sm_mode in ("lidar", "both"):
            fail("tools 同时启用 lidar 与 sensorsim，且 sensorsim.mode=%s "
                 "会重复发布 /super/sim/cloud_registered" % sm_mode)

    emit("CFG_NAME", text(data.get("name"), "name") or "robokit")
    emit("CFG_DETACH", "1" if flag(data.get("detach"), "detach") else "0")
    emit("CFG_TOOLBOX", "1" if flag(data.get("toolbox"), "toolbox") else "0")
    emit_list("CFG_TOOLS", tools)
    emit("CFG_LOG_DIR", resolve_path(text(data.get("log_dir"), "log_dir"), base))

    emit("CFG_GS_PLY", resolve_path(gs_ply, base))
    emit("CFG_GS_CONFIG", resolve_path(gs_config, base))
    emit("CFG_GS_ODOM_TOPIC", gs_odom)

    emit("CFG_LIDAR_PCD", resolve_path(ld_pcd, base))
    emit("CFG_LIDAR_CONFIG", resolve_path(ld_config, base))
    emit("CFG_LIDAR_ODOM_TOPIC", ld_odom)
    emit("CFG_LIDAR_LOCAL_TOPIC", ld_local)
    emit("CFG_LIDAR_GLOBAL_TOPIC", ld_global)
    emit("CFG_LIDAR_USE_XVFB", "1" if flag(lidar.get("use_xvfb"), "lidar.use_xvfb") else "0")
    emit("CFG_LIDAR_BACKEND", ld_backend)
    emit("CFG_LIDAR_CUDA_DEVICE", ld_device)

    emit("CFG_SENSORSIM_PCD", resolve_path(sm_pcd, base))
    emit("CFG_SENSORSIM_CONFIG", sm_config_path)
    emit("CFG_SENSORSIM_MODE", sm_mode)
    emit("CFG_SENSORSIM_USE_XVFB",
         "1" if flag(sensorsim.get("use_xvfb"), "sensorsim.use_xvfb") else "0")
    emit("CFG_SENSORSIM_BACKEND", sm_backend)
    emit("CFG_SENSORSIM_CUDA_DEVICE", sm_device)

    # Rerun overrides are emitted as exported ROBOKIT_RERUN_* variables so the
    # runtime builder can turn them into -e flags. Unset first to keep host
    # environment variables from leaking into the container.
    rerun_vars = (
        "CONFIG", "URL", "SERVE", "PORT", "APP", "RECORDING_ID", "ENTITY_PREFIX",
        "ROBOT_BODY", "IMAGE_TOPIC", "DEPTH_TOPIC", "CAMERA_INFO_TOPIC",
        "CAMERA_INFO_HZ", "IMAGE_HZ", "DEPTH_HZ", "PATH_HZ", "CLOUD_HZ",
        "ODOM_TOPIC", "ODOM_HZ", "MARKER_HZ", "MAX_POINTS",
        "CLOUD_TOPICS", "PATH_TOPICS", "MARKER_TOPICS", "MARKER_ARRAY_TOPICS",
    )
    for name in rerun_vars:
        print("unset ROBOKIT_RERUN_%s" % name)

    def export(name, value):
        if value:
            print("export %s=%s" % (name, shlex.quote(value)))

    export("ROBOKIT_RERUN_CONFIG", resolve_rerun_config(text(rerun.get("config"), "rerun.config"), base))
    export("ROBOKIT_RERUN_URL", text(rerun.get("url"), "rerun.url"))
    if flag(rerun.get("serve"), "rerun.serve"):
        export("ROBOKIT_RERUN_SERVE", "1")
    export("ROBOKIT_RERUN_PORT", number(rerun.get("port"), "rerun.port"))
    export("ROBOKIT_RERUN_APP", text(rerun.get("app"), "rerun.app"))
    export("ROBOKIT_RERUN_RECORDING_ID", text(rerun.get("recording_id"), "rerun.recording_id"))
    export("ROBOKIT_RERUN_ENTITY_PREFIX", text(rerun.get("entity_prefix"), "rerun.entity_prefix"))
    if flag(rerun.get("robot_body"), "rerun.robot_body"):
        export("ROBOKIT_RERUN_ROBOT_BODY", "1")
    export("ROBOKIT_RERUN_IMAGE_TOPIC", text(rerun.get("image_topic"), "rerun.image_topic"))
    export("ROBOKIT_RERUN_DEPTH_TOPIC", text(rerun.get("depth_topic"), "rerun.depth_topic"))
    export("ROBOKIT_RERUN_CAMERA_INFO_TOPIC", text(rerun.get("camera_info_topic"), "rerun.camera_info_topic"))
    export("ROBOKIT_RERUN_CAMERA_INFO_HZ", number(rerun.get("camera_info_hz"), "rerun.camera_info_hz"))
    export("ROBOKIT_RERUN_IMAGE_HZ", number(rerun.get("image_hz"), "rerun.image_hz"))
    export("ROBOKIT_RERUN_DEPTH_HZ", number(rerun.get("depth_hz"), "rerun.depth_hz"))
    export("ROBOKIT_RERUN_PATH_HZ", number(rerun.get("path_hz"), "rerun.path_hz"))
    export("ROBOKIT_RERUN_CLOUD_HZ", number(rerun.get("cloud_hz"), "rerun.cloud_hz"))
    export("ROBOKIT_RERUN_ODOM_TOPIC", text(rerun.get("odom_topic"), "rerun.odom_topic"))
    export("ROBOKIT_RERUN_ODOM_HZ", number(rerun.get("odom_hz"), "rerun.odom_hz"))
    export("ROBOKIT_RERUN_MARKER_HZ", number(rerun.get("marker_hz"), "rerun.marker_hz"))
    export("ROBOKIT_RERUN_MAX_POINTS", number(rerun.get("max_points"), "rerun.max_points"))
    for key, name in (("cloud_topics", "CLOUD_TOPICS"),
                      ("path_topics", "PATH_TOPICS"),
                      ("marker_topics", "MARKER_TOPICS"),
                      ("marker_array_topics", "MARKER_ARRAY_TOPICS")):
        values = items(rerun.get(key), "rerun.%s" % key)
        if values:
            export("ROBOKIT_RERUN_%s" % name, " ".join(values))


if __name__ == "__main__":
    main()
