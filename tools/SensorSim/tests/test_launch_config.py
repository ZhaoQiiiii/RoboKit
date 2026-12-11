"""Launch-config tests: read_config.py and run.sh command generation."""

import os
import shlex
import socket
import stat
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
ROBO = ROOT.parent.parent
READ_CONFIG = ROBO / "scripts" / "lib" / "read_config.py"
RUN_SH = ROBO / "scripts" / "run.sh"
RUN_SENSORSIM = ROBO / "scripts" / "runtime" / "run_sensorsim.sh"
PORT_ALLOC = ROBO / "scripts" / "lib" / "port_alloc.sh"


def parse_assignments(text):
    values = {}
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#") or line.startswith("unset "):
            continue
        if line.startswith("export "):
            line = line[len("export "):]
        if "=" not in line:
            continue
        key, raw = line.split("=", 1)
        if raw.startswith("(") and raw.endswith(")"):
            values[key] = shlex.split(raw[1:-1])
        elif raw:
            values[key] = shlex.split(raw)[0]
        else:
            values[key] = ""
    return values


def write_sensor_config(path, mode):
    data = {
        "mode": mode,
        "world_frame": "world",
        "body_frame": "base_link",
        "lidar": {
            "rate_hz": 10,
            "extrinsics": {"translation_xyz": [0, 0, 0],
                           "rotation_xyzw": [0, 0, 0, 1]},
            "marsim": {
                "is_360lidar": True,
                "polar_resolution": 0.2,
                "downsample_res": 0.1,
                "vertical_fov": 105.0,
                "sensing_blind": 0.1,
                "sensing_horizon": 10.0,
                "sensing_rate": 10,
                "lidar_type": 3,
                "depth_image_en": False,
                "inf_point_en": False,
                "print_time_consumption": False,
                "pcd_name": "",
                "pcd_path": "",
            },
        },
        "depth": {
            "width": 160, "height": 96, "fx": 80, "fy": 80,
            "cx": 79.5, "cy": 47.5, "near_m": 0.1, "far_m": 20,
            "rate_hz": 30, "point_radius_m": 0.1,
            "frame_id": "depth_optical",
            "extrinsics": {"translation_xyz": [0, 0, 0],
                           "rotation_xyzw": [-0.5, 0.5, -0.5, 0.5]},
        },
    }
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")


class LaunchConfigTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.scene = self.directory / "scene.pcd"
        self.scene.write_bytes(b"scene")
        self.sensor_config = self.directory / "sensors.yaml"
        write_sensor_config(self.sensor_config, "both")

        self.fake_bin = self.directory / "fake-bin"
        self.fake_bin.mkdir()
        fake_docker = self.fake_bin / "docker"
        fake_docker.write_text(
            "#!/bin/bash\n"
            'printf "%s\\n" "$*" >> "${FAKE_DOCKER_LOG}"\n'
            "exit 0\n", encoding="utf-8")
        fake_docker.chmod(fake_docker.stat().st_mode | stat.S_IEXEC)
        self.docker_log = self.directory / "docker.log"

    def main_config(self, tools, sensorsim_mode="both", sensor_config=None,
                    lidar_pcd=None, lidar_config=None, gsplat_config=None,
                    rerun_config=None, sensor_pcd=None):
        write_sensor_config(self.sensor_config, sensorsim_mode)
        config = {
            "profile": "robokit",
            "name": "launch-test",
            "tools": tools,
            "sensorsim": {
                "pcd": str(sensor_pcd or self.scene),
                "config": str(sensor_config or self.sensor_config),
                "use_xvfb": True,
            },
        }
        if "gsplat" in tools:
            config["gsplat"] = {"ply": str(self.scene)}
            if gsplat_config is not None:
                config["gsplat"]["config"] = gsplat_config
        if "lidar" in tools:
            config["lidar"] = {"pcd": str(lidar_pcd or self.scene)}
            if lidar_config is not None:
                config["lidar"]["config"] = lidar_config
        if rerun_config is not None:
            config["rerun"] = {"config": rerun_config}
        path = self.directory / "base.yaml"
        path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
        return path

    def run_read_config(self, config):
        return subprocess.run(
            [sys.executable, str(READ_CONFIG), str(config)],
            capture_output=True, text=True, timeout=30)

    def run_dispatcher(self, config, extra_env=None):
        env = dict(os.environ)
        env["PATH"] = str(self.fake_bin) + os.pathsep + env.get("PATH", "")
        env["FAKE_DOCKER_LOG"] = str(self.docker_log)
        env.pop("DISPLAY", None)
        for key in list(env):
            if key.startswith("SENSOR_") or key.startswith("LIDAR_"):
                env.pop(key)
        if extra_env:
            env.update(extra_env)
        return subprocess.run(
            ["bash", str(RUN_SH), "--config", str(config)],
            env=env, capture_output=True, text=True, timeout=60)

    def docker_text(self):
        return self.docker_log.read_text(encoding="utf-8")

    def test_sensorsim_cpu_backend_skips_gpu(self):
        config = self.main_config(["sensorsim"], sensor_config=self.sensor_config)
        data = yaml.safe_load(config.read_text(encoding="utf-8"))
        data["sensorsim"]["backend"] = "cpu"
        config.write_text(yaml.safe_dump(data, sort_keys=False),
                          encoding="utf-8")
        result = self.run_dispatcher(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        runs = [line for line in self.docker_text().splitlines()
                if "sensorsim /data/scene.pcd" in line]
        self.assertTrue(runs)
        self.assertIn("--runtime=runc", runs[0])
        self.assertIn("NVIDIA_VISIBLE_DEVICES=void", runs[0])
        self.assertNotIn("--gpus all", runs[0])

    def test_legacy_lidar_config_is_unchanged(self):
        config = self.main_config(["lidar"], lidar_pcd=self.scene)
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["CFG_TOOLS"], ["lidar"])
        self.assertEqual(values["CFG_LIDAR_PCD"], str(self.scene))
        self.assertEqual(values["CFG_LIDAR_USE_XVFB"], "0")
        self.assertEqual(values["CFG_SENSORSIM_MODE"], "")

        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        self.assertIn("lidar /data/scene.pcd", text)
        self.assertIn("LIDAR_POSE_PORT=", text)
        self.assertIn("LIDAR_CLOUD_PORT=", text)
        self.assertIn("LIDAR_LOCAL_TOPIC=/super/sim/cloud_registered", text)
        self.assertIn("LIDAR_GLOBAL_TOPIC=/super/sim/global_pc", text)
        self.assertNotIn("sensorsim /data/scene.pcd", text)

    def test_lidar_config_path_is_emitted(self):
        lidar_config = self.directory / "lidar-sensors.yaml"
        lidar_config.write_text("mode: lidar\n", encoding="utf-8")
        config = self.main_config(["lidar"], lidar_config="lidar-sensors.yaml")
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["CFG_LIDAR_CONFIG"], str(lidar_config))

    def test_default_lidar_config_uses_sensorsim_config(self):
        config = self.main_config(["lidar"])
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(
            values["CFG_LIDAR_CONFIG"], str(self.sensor_config))

    def test_lidar_dispatch_mounts_sensor_config(self):
        lidar_config = self.directory / "lidar-sensors.yaml"
        lidar_config.write_text("mode: lidar\n", encoding="utf-8")
        config = self.main_config(["lidar"], lidar_config="lidar-sensors.yaml")
        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        self.assertIn(
            "-v %s:/data/lidar-config.yaml:ro" % lidar_config, text)
        self.assertIn("LIDAR_CONFIG=/data/lidar-config.yaml", text)

    def test_lidar_dispatch_defaults_to_sensorsim_config(self):
        config = self.main_config(["lidar"])
        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        self.assertIn(
            "-v %s:/data/lidar-config.yaml:ro" % self.sensor_config, text)
        self.assertIn("LIDAR_CONFIG=/data/lidar-config.yaml", text)

    def test_gsplat_config_path_is_emitted(self):
        render_config = self.directory / "render.yaml"
        render_config.write_text("render: {}\n", encoding="utf-8")
        config = self.main_config(["gsplat"], gsplat_config="render.yaml")
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["CFG_GS_CONFIG"], str(render_config))

    def test_default_gsplat_config_is_empty(self):
        config = self.main_config(["gsplat"])
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["CFG_GS_CONFIG"], "")

    def test_gsplat_dispatch_mounts_default_config(self):
        config = self.main_config(["gsplat"])
        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        default_config = ROBO / "logs" / "configs" / "gsplat.yaml"
        self.assertIn(
            "-v %s:/opt/gsplat-render/config/params.yaml:ro" % default_config,
            text)

    def test_gsplat_dispatch_mounts_explicit_config(self):
        render_config = self.directory / "render.yaml"
        render_config.write_text("render: {}\n", encoding="utf-8")
        config = self.main_config(["gsplat"], gsplat_config="render.yaml")
        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        self.assertIn(
            "-v %s:/opt/gsplat-render/config/params.yaml:ro" % render_config,
            text)

    def test_rerun_file_next_to_run_config_becomes_host_path(self):
        rerun_config = self.directory / "rerun.yaml"
        rerun_config.write_text("version: 1\nstreams: []\n", encoding="utf-8")
        config = self.main_config(["gsplat"], rerun_config="rerun.yaml")
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["ROBOKIT_RERUN_CONFIG"], str(rerun_config))

    def test_rerun_builtin_name_stays_name(self):
        config = self.main_config(["gsplat"], rerun_config="example")
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["ROBOKIT_RERUN_CONFIG"], "example")

    def test_sensorsim_depth_only(self):
        config = self.main_config(["sensorsim"], sensorsim_mode="depth")
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["CFG_TOOLS"], ["sensorsim"])
        self.assertEqual(values["CFG_SENSORSIM_MODE"], "depth")
        self.assertEqual(values["CFG_SENSORSIM_PCD"], str(self.scene))
        self.assertEqual(values["CFG_SENSORSIM_CONFIG"], str(self.sensor_config))
        self.assertEqual(values["CFG_SENSORSIM_USE_XVFB"], "1")

        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        self.assertIn("sensorsim /data/scene.pcd /data/sensor-config/sensors.yaml", text)
        self.assertIn("SENSOR_POSE_PORT=", text)
        self.assertIn("SENSOR_DEPTH_PORT=", text)
        self.assertNotIn("SENSOR_CLOUD_PORT=", text)
        self.assertIn("-v %s:/data/sensor-config:ro" % self.directory, text)
        self.assertIn("SENSOR_USE_XVFB=1", text)

    def test_sensorsim_accepts_ply_scene(self):
        ply_scene = self.directory / "scene.ply"
        ply_scene.write_bytes(b"ply\n")
        config = self.main_config(["sensorsim"], sensorsim_mode="depth",
                                  sensor_pcd=ply_scene)
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["CFG_SENSORSIM_PCD"], str(ply_scene))

        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        self.assertIn("-v %s:/data/scene.pcd:ro" % ply_scene, text)

    def test_sensorsim_both_mode(self):
        config = self.main_config(["sensorsim"], sensorsim_mode="both")
        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        for name in ("SENSOR_POSE_PORT", "SENSOR_CLOUD_PORT", "SENSOR_DEPTH_PORT"):
            self.assertIn(name + "=", text)

    def test_sensorsim_lidar_only(self):
        config = self.main_config(["sensorsim"], sensorsim_mode="lidar")
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["CFG_SENSORSIM_MODE"], "lidar")

        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        self.assertIn("SENSOR_POSE_PORT=", text)
        self.assertIn("SENSOR_CLOUD_PORT=", text)
        self.assertNotIn("SENSOR_DEPTH_PORT=", text)

    def test_duplicate_topics_rejected(self):
        config = self.main_config(["lidar", "sensorsim"], sensorsim_mode="both")
        result = self.run_read_config(config)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("cloud_registered", result.stderr)

    def test_depth_only_coexists_with_legacy_lidar(self):
        config = self.main_config(["lidar", "sensorsim"], sensorsim_mode="depth")
        result = self.run_read_config(config)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["CFG_TOOLS"], ["lidar", "sensorsim"])
        self.assertEqual(values["CFG_SENSORSIM_MODE"], "depth")

        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        self.assertIn("SENSORSIM_WITH_LEGACY_LIDAR=1", text)
        self.assertIn("LIDAR_POSE_PORT=", text)
        self.assertIn("SENSOR_POSE_PORT=", text)
        self.assertEqual(text.count("-v %s:/data/scene.pcd:ro" % self.scene), 1)
        self.assertIn("sensorsim /data/scene.pcd", text)

    def test_occupied_19084_does_not_matter(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(("127.0.0.1", 19084))
        listener.listen(1)
        self.addCleanup(listener.close)
        config = self.main_config(["sensorsim"], sensorsim_mode="both")
        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        self.assertIn("SENSOR_POSE_PORT=19100", text)
        self.assertIn("SENSOR_CLOUD_PORT=19101", text)
        self.assertIn("SENSOR_DEPTH_PORT=19102", text)

    def test_auto_shift_when_default_occupied(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(("127.0.0.1", 19100))
        listener.listen(1)
        self.addCleanup(listener.close)
        config = self.main_config(["sensorsim"], sensorsim_mode="both")
        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)
        text = self.docker_text()
        self.assertIn("SENSOR_POSE_PORT=19101", text)
        self.assertIn("SENSOR_CLOUD_PORT=19102", text)
        self.assertIn("SENSOR_DEPTH_PORT=19103", text)

    def test_explicit_occupied_port_fails(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        occupied = listener.getsockname()[1]
        self.addCleanup(listener.close)
        config = self.main_config(["sensorsim"], sensorsim_mode="both")
        dispatch = self.run_dispatcher(config, extra_env={
            "SENSOR_POSE_PORT": str(occupied),
            "SENSOR_CLOUD_PORT": str(occupied + 1),
            "SENSOR_DEPTH_PORT": str(occupied + 2),
        })
        self.assertNotEqual(dispatch.returncode, 0)
        self.assertIn("被占用", dispatch.stderr)
        self.assertNotIn("sensorsim /data/scene.pcd", self.docker_text())

    def test_explicit_ports_released_after_run(self):
        def free_port():
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
                probe.bind(("127.0.0.1", 0))
                return probe.getsockname()[1]

        config = self.main_config(["sensorsim"], sensorsim_mode="both")
        environment = {
            "SENSOR_POSE_PORT": str(free_port()),
            "SENSOR_CLOUD_PORT": str(free_port()),
            "SENSOR_DEPTH_PORT": str(free_port()),
        }
        first = self.run_dispatcher(config, extra_env=environment)
        self.assertEqual(first.returncode, 0, first.stderr)
        second = self.run_dispatcher(config, extra_env=environment)
        self.assertEqual(second.returncode, 0, second.stderr)

    def test_handwritten_fixtures_are_not_ignored(self):
        gitignore = (ROBO / ".gitignore").read_text(encoding="utf-8")
        self.assertNotIn("/tools/SensorSim/tests/data/\n", gitignore)
        self.assertIn("/tools/SensorSim/tests/data/depth_scenes/", gitignore)
        self.assertIn("/tools/SensorSim/tests/data/small_map.pcd", gitignore)
        for relative in ("golden_depth_header_v2.json", "sensors/both.yaml",
                         "sensors/depth_only.yaml", "sensors/server_fast.yaml"):
            self.assertTrue((ROOT / "tests" / "data" / relative).is_file(),
                            relative)

    def test_quoted_mode_is_accepted(self):
        config = self.main_config(["sensorsim"], sensorsim_mode="depth")
        text = self.sensor_config.read_text(encoding="utf-8")
        text = text.replace("mode: depth", 'mode: "depth"  # quoted mode')
        self.sensor_config.write_text(text, encoding="utf-8")
        dispatch = self.run_dispatcher(config)
        self.assertEqual(dispatch.returncode, 0, dispatch.stderr)

    def test_sensor_sim_script_forwards_to_runner(self):
        write_sensor_config(self.sensor_config, "depth")
        env = dict(os.environ)
        env["PATH"] = str(self.fake_bin) + os.pathsep + env.get("PATH", "")
        env["FAKE_DOCKER_LOG"] = str(self.docker_log)
        env.pop("DISPLAY", None)
        for key in list(env):
            if key.startswith("SENSOR_") or key.startswith("LIDAR_"):
                env.pop(key)
        result = subprocess.run(
            ["bash", str(ROOT / "scripts" / "run.sh"),
             "--sensor-config", str(self.sensor_config),
             "--use-xvfb", str(self.scene)],
            env=env, capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stderr)
        text = self.docker_text()
        self.assertIn(
            "sensorsim /data/scene.pcd /data/sensor-config/sensors.yaml", text)
        self.assertIn("SENSOR_USE_XVFB=1", text)

    def test_config_layout_is_centralized(self):
        for name in ("gsplat.yaml", "rerun.yaml", "sensorsim.yaml"):
            self.assertFalse((ROBO / "configs" / name).exists(), name)
        base = yaml.safe_load(
            (ROBO / "configs" / "base.yaml").read_text(encoding="utf-8"))
        sensorsim = base["sensorsim"]["params"]
        self.assertIn("marsim", sensorsim["lidar"])
        self.assertNotIn("config", sensorsim["lidar"])

        flat = yaml.safe_load(
            (ROOT / "tests" / "data" / "marsim_params.yaml").read_text(
                encoding="utf-8"))
        self.assertEqual(sensorsim["lidar"]["marsim"], flat)

        self.assertFalse(
            (ROOT.parent / "GsplatRender" / "config" / "params.yaml").exists())
        self.assertFalse(
            (ROOT.parent / "RerunBridge" / "config" / "example.yaml").exists())

        result = self.run_read_config(ROBO / "configs" / "base.yaml")
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertTrue(
            values["CFG_GS_CONFIG"].endswith("gsplat.resolved.yaml"))
        self.assertTrue(
            values["ROBOKIT_RERUN_CONFIG"].endswith("rerun.resolved.yaml"))
        self.assertTrue(
            values["CFG_SENSORSIM_CONFIG"].endswith("sensorsim.resolved.yaml"))

    def test_port_alloc_helper(self):
        result = subprocess.run(
            ["bash", str(PORT_ALLOC)], capture_output=True, text=True)
        # Sourcing the helper has no side effects.
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
