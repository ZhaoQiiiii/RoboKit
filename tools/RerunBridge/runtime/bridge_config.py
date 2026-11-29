"""Parse a Rerun bridge profile into a normalized JSON configuration.

The entrypoint runs this with the system Python (which has PyYAML); the tee
and sink only read the normalized JSON, so they never need PyYAML.
"""

import argparse
import json
import os
import sys

import yaml

DEFAULT_RERUN = {
    "url": "rerun+http://127.0.0.1:9876/proxy",
    "serve": False,
    "port": 9880,
    "app": "rerun-bridge",
    "recording_id": None,
    "entity_prefix": "/world",
    "world_root": "/world",
    "blueprint": "auto",
}

DEFAULT_ROS = {
    "node_name": "rerun_bridge_tee",
    "sink": "127.0.0.1:19084",
}

SUPPORTED_TYPES = {
    "compressed_image": {"default_suffix": "perception/camera/color", "hz": 15.0},
    "depth": {"default_suffix": "perception/camera/depth", "hz": 5.0},
    "camera_info": {"default_suffix": "perception/camera", "hz": 1.0},
    "point_cloud2": {"default_suffix": "perception/lidar/cloud", "hz": 5.0},
    "odometry": {"default_suffix": "odom", "hz": 10.0},
    "path": {"default_suffix": "planning/path", "hz": 5.0},
    "marker": {"default_suffix": "markers", "hz": 5.0},
    "marker_array": {"default_suffix": "markers", "hz": 5.0},
}

TYPE_KEYS = {
    "compressed_image": set(),
    "depth": set(),
    "camera_info": set(),
    "point_cloud2": {"max_points"},
    "odometry": {"trail", "robot_body", "robot_entity", "max_trail_points"},
    "path": set(),
    "marker": set(),
    "marker_array": set(),
}

COMMON_STREAM_KEYS = {"topic", "type", "entity", "hz", "enabled"}

NEW_KEYS = {"version", "rerun", "ros", "streams"}

RERUN_KEYS = {
    "url",
    "serve",
    "port",
    "app",
    "recording_id",
    "entity_prefix",
    "world_root",
    "blueprint",
}

ROS_KEYS = {"node_name", "sink"}

LEGACY_KEYS = {
    "url",
    "serve",
    "port",
    "app",
    "recording_id",
    "entity_prefix",
    "robot_body",
    "image_topic",
    "depth_topic",
    "camera_info_topic",
    "cloud_topics",
    "path_topics",
    "odom_topic",
    "marker_topics",
    "marker_array_topics",
    "image_hz",
    "depth_hz",
    "camera_info_hz",
    "cloud_hz",
    "path_hz",
    "odom_hz",
    "marker_hz",
    "max_points",
}

GLOBAL_RERUN_ENV = {
    "url": "ROBOKIT_RERUN_URL",
    "serve": "ROBOKIT_RERUN_SERVE",
    "port": "ROBOKIT_RERUN_PORT",
    "app": "ROBOKIT_RERUN_APP",
    "recording_id": "ROBOKIT_RERUN_RECORDING_ID",
    "entity_prefix": "ROBOKIT_RERUN_ENTITY_PREFIX",
    "world_root": "ROBOKIT_RERUN_WORLD_ROOT",
    "blueprint": "ROBOKIT_RERUN_BLUEPRINT",
}

GLOBAL_ROS_ENV = {
    "node_name": "ROBOKIT_RERUN_NODE_NAME",
    "sink": "ROBOKIT_RERUN_SINK",
}

TOPIC_ENV = {
    "ROBOKIT_RERUN_IMAGE_TOPIC": ("compressed_image", False),
    "ROBOKIT_RERUN_DEPTH_TOPIC": ("depth", False),
    "ROBOKIT_RERUN_CAMERA_INFO_TOPIC": ("camera_info", False),
    "ROBOKIT_RERUN_ODOM_TOPIC": ("odometry", False),
    "ROBOKIT_RERUN_CLOUD_TOPICS": ("point_cloud2", True),
    "ROBOKIT_RERUN_PATH_TOPICS": ("path", True),
    "ROBOKIT_RERUN_MARKER_TOPICS": ("marker", True),
    "ROBOKIT_RERUN_MARKER_ARRAY_TOPICS": ("marker_array", True),
}

HZ_ENV = {
    "compressed_image": "ROBOKIT_RERUN_IMAGE_HZ",
    "depth": "ROBOKIT_RERUN_DEPTH_HZ",
    "camera_info": "ROBOKIT_RERUN_CAMERA_INFO_HZ",
    "point_cloud2": "ROBOKIT_RERUN_CLOUD_HZ",
    "path": "ROBOKIT_RERUN_PATH_HZ",
    "odometry": "ROBOKIT_RERUN_ODOM_HZ",
    "marker": "ROBOKIT_RERUN_MARKER_HZ",
    "marker_array": "ROBOKIT_RERUN_MARKER_HZ",
}


def normalize_entity(value):
    """Return an absolute Rerun entity path without a trailing slash."""
    text = str(value).strip()
    if not text:
        return ""
    if not text.startswith("/"):
        text = "/" + text
    text = text.rstrip("/")
    return text or "/"


def entity_path(prefix, suffix):
    prefix = normalize_entity(prefix)
    suffix = str(suffix).strip().strip("/")
    if not prefix:
        prefix = "/"
    if not suffix:
        return prefix
    if prefix == "/":
        return "/" + suffix
    return "%s/%s" % (prefix, suffix)


def split_topic_spec(spec):
    """Split ``topic@entity`` into the ROS topic and the optional entity base."""
    topic, separator, base = str(spec).partition("@")
    return topic.strip(), base.strip() if separator else ""


def _as_bool(value, field):
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        lowered = value.strip().lower()
        if lowered in ("1", "true", "yes", "on"):
            return True
        if lowered in ("0", "false", "no", "off"):
            return False
    raise ValueError("%s must be a boolean" % field)


def _as_float(value, field):
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError("%s must be a number" % field)
    if number != number or number in (float("inf"), float("-inf")):
        raise ValueError("%s must be finite" % field)
    return number


def _as_int(value, field, minimum=1):
    try:
        number = int(value)
    except (TypeError, ValueError):
        raise ValueError("%s must be an integer" % field)
    if number < minimum:
        raise ValueError("%s must be >= %d" % (field, minimum))
    return number


def _as_str(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("%s must be a non-empty string" % field)
    return value.strip()


def _topic_list(value):
    if value is None:
        return []
    if isinstance(value, str):
        return value.split()
    if isinstance(value, list):
        return [str(item) for item in value if str(item).strip()]
    raise ValueError("topic list must be a string or a list")


def normalize_stream(raw, prefix):
    if not isinstance(raw, dict):
        raise ValueError("stream must be a mapping")
    stream_type = raw.get("type")
    if stream_type not in SUPPORTED_TYPES:
        raise ValueError("unsupported stream type: %r" % (stream_type,))
    allowed = COMMON_STREAM_KEYS | TYPE_KEYS[stream_type]
    unknown = set(raw) - allowed
    if unknown:
        raise ValueError(
            "unknown %s stream keys: %s" % (stream_type, sorted(unknown))
        )
    topic = _as_str(raw.get("topic"), "stream.topic")
    defaults = SUPPORTED_TYPES[stream_type]
    entity = normalize_entity(raw["entity"]) if raw.get("entity") else ""
    if not entity:
        entity = entity_path(prefix, defaults["default_suffix"])
    hz = _as_float(raw.get("hz", defaults["hz"]), "stream.hz")
    if hz < 0:
        raise ValueError("stream.hz must be >= 0")
    stream = {
        "topic": topic,
        "type": stream_type,
        "entity": entity,
        "hz": hz,
        "enabled": _as_bool(raw.get("enabled", True), "stream.enabled"),
    }
    if stream_type == "point_cloud2":
        stream["max_points"] = _as_int(
            raw.get("max_points", 20000), "stream.max_points"
        )
    elif stream_type == "odometry":
        stream["trail"] = _as_bool(raw.get("trail", True), "stream.trail")
        stream["robot_body"] = _as_bool(
            raw.get("robot_body", False), "stream.robot_body"
        )
        robot_entity = raw.get("robot_entity") or entity_path(prefix, "state/robot")
        stream["robot_entity"] = normalize_entity(robot_entity)
        stream["max_trail_points"] = _as_int(
            raw.get("max_trail_points", 10000), "stream.max_trail_points"
        )
    return stream


def _normalize_rerun(raw):
    unknown = set(raw) - RERUN_KEYS
    if unknown:
        raise ValueError("unknown rerun keys: %s" % sorted(unknown))
    rerun = dict(DEFAULT_RERUN)
    for key, value in raw.items():
        if value is not None:
            rerun[key] = value
    rerun["serve"] = _as_bool(rerun["serve"], "rerun.serve")
    rerun["port"] = _as_int(rerun["port"], "rerun.port")
    if rerun["serve"]:
        rerun["url"] = str(rerun["url"] or "").strip()
    else:
        rerun["url"] = _as_str(rerun["url"], "rerun.url")
    rerun["app"] = _as_str(rerun["app"], "rerun.app")
    rerun["entity_prefix"] = normalize_entity(rerun["entity_prefix"])
    if not rerun["entity_prefix"]:
        raise ValueError("rerun.entity_prefix must not be empty")
    rerun["world_root"] = normalize_entity(rerun["world_root"])
    if not rerun["world_root"]:
        raise ValueError("rerun.world_root must not be empty")
    rerun["blueprint"] = _as_str(rerun["blueprint"], "rerun.blueprint")
    if rerun["blueprint"] not in ("auto", "none"):
        raise ValueError("rerun.blueprint must be 'auto' or 'none'")
    recording_id = rerun.get("recording_id")
    rerun["recording_id"] = None if recording_id in (None, "") else str(recording_id)
    return rerun


def _normalize_ros(raw):
    unknown = set(raw) - ROS_KEYS
    if unknown:
        raise ValueError("unknown ros keys: %s" % sorted(unknown))
    ros = dict(DEFAULT_ROS)
    for key, value in raw.items():
        if value is not None:
            ros[key] = value
    ros["node_name"] = _as_str(ros["node_name"], "ros.node_name")
    ros["sink"] = _as_str(ros["sink"], "ros.sink")
    return ros


def normalize_new(data, environ):
    version = data.get("version", 1)
    if version != 1:
        raise ValueError("unsupported config version: %r" % (version,))
    raw_rerun = data.get("rerun", {})
    if raw_rerun is None:
        raw_rerun = {}
    if not isinstance(raw_rerun, dict):
        raise ValueError("rerun must be a mapping")
    raw_rerun = dict(raw_rerun)
    for key, env in GLOBAL_RERUN_ENV.items():
        if env in environ:
            raw_rerun[key] = environ[env]
    raw_ros = data.get("ros", {})
    if raw_ros is None:
        raw_ros = {}
    if not isinstance(raw_ros, dict):
        raise ValueError("ros must be a mapping")
    raw_ros = dict(raw_ros)
    for key, env in GLOBAL_ROS_ENV.items():
        if env in environ:
            raw_ros[key] = environ[env]
    rerun = _normalize_rerun(raw_rerun)
    ros = _normalize_ros(raw_ros)
    streams_raw = data.get("streams", [])
    if not isinstance(streams_raw, list):
        raise ValueError("streams must be a list")
    streams = [normalize_stream(item, rerun["entity_prefix"]) for item in streams_raw]
    return {"version": 1, "rerun": rerun, "ros": ros, "streams": streams}


def normalize_legacy(data, environ):
    unknown = set(data) - LEGACY_KEYS
    if unknown:
        raise ValueError("unknown legacy keys: %s" % sorted(unknown))
    legacy = dict(data)
    for key, env in GLOBAL_RERUN_ENV.items():
        if key in ("world_root", "blueprint"):
            continue
        if env in environ:
            legacy[key] = environ[env]
    if "ROBOKIT_RERUN_ROBOT_BODY" in environ:
        legacy["robot_body"] = environ["ROBOKIT_RERUN_ROBOT_BODY"]

    raw_rerun = {}
    for key in ("url", "serve", "port", "app", "recording_id", "entity_prefix"):
        if key in legacy:
            raw_rerun[key] = legacy[key]
    for key in ("world_root", "blueprint"):
        if key in legacy:
            raw_rerun[key] = legacy[key]
        env = GLOBAL_RERUN_ENV[key]
        if env in environ:
            raw_rerun[key] = environ[env]
    rerun = _normalize_rerun(raw_rerun)
    ros = _normalize_ros({})
    prefix = rerun["entity_prefix"]

    streams = []

    def add(spec, stream_type, hz, **options):
        if spec is None:
            return
        topic, base = split_topic_spec(spec)
        if not topic:
            return
        raw = {"topic": topic, "type": stream_type, "hz": hz}
        if base:
            raw["entity"] = base
        raw.update(options)
        streams.append(normalize_stream(raw, prefix))

    add(legacy.get("image_topic"), "compressed_image", legacy.get("image_hz", 15.0))
    add(legacy.get("depth_topic"), "depth", legacy.get("depth_hz", 5.0))
    add(
        legacy.get("camera_info_topic"),
        "camera_info",
        legacy.get("camera_info_hz", 1.0),
    )
    for spec in _topic_list(legacy.get("cloud_topics")):
        add(
            spec,
            "point_cloud2",
            legacy.get("cloud_hz", 5.0),
            max_points=legacy.get("max_points", 20000),
        )
    for spec in _topic_list(legacy.get("path_topics")):
        add(spec, "path", legacy.get("path_hz", 5.0))
    add(
        legacy.get("odom_topic"),
        "odometry",
        legacy.get("odom_hz", 10.0),
        trail=True,
        robot_body=legacy.get("robot_body", False),
    )
    for spec in _topic_list(legacy.get("marker_topics")):
        add(spec, "marker", legacy.get("marker_hz", 5.0))
    for spec in _topic_list(legacy.get("marker_array_topics")):
        add(spec, "marker_array", legacy.get("marker_hz", 5.0))

    print(
        "bridge_config: flat config is deprecated; "
        "use version/rerun/ros/streams",
        file=sys.stderr,
    )
    return {"version": 1, "rerun": rerun, "ros": ros, "streams": streams}


def _replace_topic(config, stream_type, value):
    topic, base = split_topic_spec(value)
    if not topic:
        return
    for stream in config["streams"]:
        if stream["type"] == stream_type:
            stream["topic"] = topic
            if base:
                stream["entity"] = normalize_entity(base)
            return
    raw = {"topic": topic, "type": stream_type}
    if base:
        raw["entity"] = base
    config["streams"].append(
        normalize_stream(raw, config["rerun"]["entity_prefix"])
    )


def _replace_topic_list(config, stream_type, value):
    specs = _topic_list(value)
    if not specs:
        return
    old = [s for s in config["streams"] if s["type"] == stream_type]
    template = old[0] if old else None
    kept = [s for s in config["streams"] if s["type"] != stream_type]
    new_streams = []
    for spec in specs:
        topic, base = split_topic_spec(spec)
        if not topic:
            continue
        raw = {"topic": topic, "type": stream_type}
        if template is not None:
            raw["hz"] = template["hz"]
            for key in TYPE_KEYS[stream_type]:
                if key in template:
                    raw[key] = template[key]
        if base:
            raw["entity"] = base
        new_streams.append(
            normalize_stream(raw, config["rerun"]["entity_prefix"])
        )
    config["streams"] = kept + new_streams


def _apply_global_environment(config, environ):
    rerun = config["rerun"]
    if "ROBOKIT_RERUN_URL" in environ:
        rerun["url"] = _as_str(environ["ROBOKIT_RERUN_URL"], "ROBOKIT_RERUN_URL")
    if "ROBOKIT_RERUN_SERVE" in environ:
        rerun["serve"] = _as_bool(
            environ["ROBOKIT_RERUN_SERVE"], "ROBOKIT_RERUN_SERVE"
        )
    if "ROBOKIT_RERUN_PORT" in environ:
        rerun["port"] = _as_int(
            environ["ROBOKIT_RERUN_PORT"], "ROBOKIT_RERUN_PORT"
        )
    if "ROBOKIT_RERUN_APP" in environ:
        rerun["app"] = _as_str(environ["ROBOKIT_RERUN_APP"], "ROBOKIT_RERUN_APP")
    if "ROBOKIT_RERUN_RECORDING_ID" in environ:
        value = environ["ROBOKIT_RERUN_RECORDING_ID"].strip()
        rerun["recording_id"] = value or None
    if "ROBOKIT_RERUN_ENTITY_PREFIX" in environ:
        rerun["entity_prefix"] = normalize_entity(
            environ["ROBOKIT_RERUN_ENTITY_PREFIX"]
        )
    if "ROBOKIT_RERUN_WORLD_ROOT" in environ:
        rerun["world_root"] = normalize_entity(
            environ["ROBOKIT_RERUN_WORLD_ROOT"]
        )
    if "ROBOKIT_RERUN_BLUEPRINT" in environ:
        rerun["blueprint"] = environ["ROBOKIT_RERUN_BLUEPRINT"].strip()
    ros = config["ros"]
    if "ROBOKIT_RERUN_NODE_NAME" in environ:
        ros["node_name"] = _as_str(
            environ["ROBOKIT_RERUN_NODE_NAME"], "ROBOKIT_RERUN_NODE_NAME"
        )
    if "ROBOKIT_RERUN_SINK" in environ:
        ros["sink"] = _as_str(environ["ROBOKIT_RERUN_SINK"], "ROBOKIT_RERUN_SINK")


def _apply_hz_environment(config, environ):
    for stream_type, env in HZ_ENV.items():
        if env not in environ:
            continue
        hz = _as_float(environ[env], env)
        if hz < 0:
            raise ValueError("%s must be >= 0" % env)
        for stream in config["streams"]:
            if stream["type"] == stream_type:
                stream["hz"] = hz
    if "ROBOKIT_RERUN_MAX_POINTS" in environ:
        max_points = _as_int(
            environ["ROBOKIT_RERUN_MAX_POINTS"], "ROBOKIT_RERUN_MAX_POINTS"
        )
        for stream in config["streams"]:
            if stream["type"] == "point_cloud2":
                stream["max_points"] = max_points
    if "ROBOKIT_RERUN_ROBOT_BODY" in environ:
        robot_body = _as_bool(
            environ["ROBOKIT_RERUN_ROBOT_BODY"], "ROBOKIT_RERUN_ROBOT_BODY"
        )
        for stream in config["streams"]:
            if stream["type"] == "odometry":
                stream["robot_body"] = robot_body


def _warn_duplicate_entities(streams):
    seen = set()
    duplicates = set()
    for stream in streams:
        entity = stream["entity"]
        if entity in seen:
            duplicates.add(entity)
        else:
            seen.add(entity)
    for entity in sorted(duplicates):
        print(
            "bridge_config: warning: duplicate entity %s" % entity,
            file=sys.stderr,
        )


def validate(config):
    rerun = config["rerun"]
    if not rerun["entity_prefix"]:
        raise ValueError("rerun.entity_prefix must not be empty")
    if not rerun["world_root"]:
        raise ValueError("rerun.world_root must not be empty")
    if rerun["blueprint"] not in ("auto", "none"):
        raise ValueError("rerun.blueprint must be 'auto' or 'none'")
    sink = config["ros"]["sink"]
    host, separator, port = sink.rpartition(":")
    if not separator or not host or not port.isdigit():
        raise ValueError("ros.sink must be host:port, got %r" % (sink,))


def normalize_config(data, environ=None):
    environ = os.environ if environ is None else environ
    if not isinstance(data, dict) or not data:
        raise ValueError("config must be a non-empty mapping")
    unknown = set(data) - NEW_KEYS - LEGACY_KEYS
    if unknown:
        raise ValueError("unknown config keys: %s" % sorted(unknown))
    new_format = "streams" in data or "version" in data
    legacy_present = bool(set(data) & LEGACY_KEYS)
    if new_format and legacy_present:
        raise ValueError("cannot mix 'streams'/'version' with flat legacy keys")
    if new_format:
        config = normalize_new(data, environ)
    else:
        config = normalize_legacy(data, environ)
    _apply_global_environment(config, environ)
    for env, (stream_type, is_list) in TOPIC_ENV.items():
        if env not in environ:
            continue
        if is_list:
            _replace_topic_list(config, stream_type, environ[env])
        else:
            _replace_topic(config, stream_type, environ[env])
    _apply_hz_environment(config, environ)
    _warn_duplicate_entities(config["streams"])
    validate(config)
    return config


def load_config(path, environ=None):
    with open(path, encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    return normalize_config(data, environ)


def write_config_json(config, path):
    directory = os.path.dirname(os.path.abspath(path))
    if directory:
        os.makedirs(directory, exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(config, handle, ensure_ascii=False, indent=2)
        handle.write("\n")


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", help="bridge profile YAML")
    parser.add_argument("--out", help="write the normalized JSON to this path")
    args = parser.parse_args(argv[1:])
    try:
        config = load_config(args.config)
    except (OSError, ValueError, yaml.YAMLError) as error:
        print("bridge_config: %s" % error, file=sys.stderr)
        return 2
    if args.out:
        write_config_json(config, args.out)
    else:
        print(json.dumps(config, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
