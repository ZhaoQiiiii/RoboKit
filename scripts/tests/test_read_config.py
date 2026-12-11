"""Tests for the read_config.py CLI: overlays and resolved output."""

import hashlib
import json
import os
import shlex
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]


def parse_assignments(stdout):
    values = {}
    for line in stdout.splitlines():
        if not line or line.startswith(("unset ", "export ")):
            continue
        if "=" not in line:
            continue
        name, raw = line.split("=", 1)
        parts = shlex.split(raw)
        values[name] = parts[0] if parts else ""
    return values


class ReadConfigCliTests(unittest.TestCase):
    def setUp(self):
        self.tempdir = tempfile.TemporaryDirectory()
        self.addCleanup(self.tempdir.cleanup)
        self.dir = Path(self.tempdir.name)
        self.sensor_config = self.dir / "sensorsim.yaml"
        self.sensor_config.write_text("mode: depth\n", encoding="utf-8")

    def write(self, name, text):
        path = self.dir / name
        path.write_text(text, encoding="utf-8")
        return path

    def base_config(self):
        return self.write("base.yaml", """
profile: robokit
tools: [sensorsim]
sensorsim:
  pcd: /tmp/a.pcd
  config: %s
  backend: auto
  cuda_device: 0
""" % self.sensor_config)

    def run_cli(self, *args):
        return subprocess.run(
            [sys.executable, "scripts/lib/read_config.py", *map(str, args)],
            cwd=REPO_ROOT, capture_output=True, text=True)

    def test_overlay_overrides_and_keeps_base(self):
        overlay = self.write("overlay.yaml", """
sensorsim:
  backend: cuda
""")
        result = self.run_cli(self.base_config(), "--overlay", overlay)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["CFG_SENSORSIM_BACKEND"], "cuda")
        self.assertEqual(values["CFG_SENSORSIM_CUDA_DEVICE"], "0")

    def test_identity_mutation_exits_2(self):
        overlay = self.write("overlay.yaml", "profile: other-profile\n")
        result = self.run_cli(self.base_config(), "--overlay", overlay)
        self.assertEqual(result.returncode, 2)
        self.assertIn("overlay_identity_mutation", result.stderr)

    def test_resolved_out_writes_files(self):
        overlay = self.write("overlay.yaml", """
sensorsim:
  backend: cuda
""")
        out_dir = self.dir / "resolved"
        result = self.run_cli(
            self.base_config(), "--overlay", overlay,
            "--resolved-out", out_dir)
        self.assertEqual(result.returncode, 0, result.stderr)

        resolved = json.loads(
            (out_dir / "run_config.resolved.json").read_text(encoding="utf-8"))
        self.assertEqual(resolved["sensorsim"]["backend"], "cuda")

        sources = json.loads(
            (out_dir / "run_config.sources.json").read_text(encoding="utf-8"))
        self.assertEqual(len(sources["sources"]), 2)
        for entry in sources["sources"]:
            path = Path(entry["path"])
            self.assertEqual(
                entry["sha256"],
                hashlib.sha256(path.read_bytes()).hexdigest())

    def test_runtime_fields_and_container_image(self):
        base = self.write("base.yaml", """
profile: robokit
tools: [sensorsim]
container:
  image: robokit:test
  gpus: device=0,1
  network: bridge
  ipc: host
  user: "1000:1000"
  mounts:
    - {source: /tmp/data, target: /data, mode: ro}
  extra_env:
    FOO: bar
sensorsim:
  pcd: /tmp/a.pcd
  config: %s
  host: 10.0.0.2
  pose_port: 19100
  cloud_port: auto
  depth_port: 19102
  backend: cpu
  cuda_device: 1
  extra_args: ["--foo", "bar baz"]
""" % self.sensor_config)
        result = self.run_cli(base)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["IMAGE"], "robokit:test")
        self.assertEqual(values["ROBOKIT_GPUS"], "device=0,1")
        self.assertEqual(values["ROBOKIT_NETWORK"], "bridge")
        self.assertEqual(values["ROBOKIT_IPC"], "host")
        self.assertEqual(values["ROBOKIT_USER"], "1000:1000")
        self.assertEqual(values["SENSOR_HOST"], "10.0.0.2")
        self.assertEqual(values["SENSOR_POSE_PORT"], "19100")
        self.assertEqual(values["SENSOR_CLOUD_PORT"], "")
        self.assertEqual(values["SENSOR_DEPTH_PORT"], "19102")
        self.assertEqual(values["CFG_SENSORSIM_BACKEND"], "cpu")
        self.assertEqual(values["CFG_SENSORSIM_CUDA_DEVICE"], "1")
        self.assertIn("CFG_EXTRA_MOUNTS=(/tmp/data:/data:ro)",
                      result.stdout)
        self.assertIn("CFG_EXTRA_ENV=(FOO=bar)", result.stdout)
        self.assertIn(
            "CFG_SENSORSIM_EXTRA_ARGS=(--foo 'bar baz')", result.stdout)

    def test_image_env_fallback(self):
        base = self.write("base.yaml", """
profile: robokit
tools: [sensorsim]
sensorsim:
  pcd: /tmp/a.pcd
  config: %s
""" % self.sensor_config)
        env = dict(os.environ)
        env["IMAGE"] = "env-image"
        result = subprocess.run(
            [sys.executable, "scripts/lib/read_config.py", str(base)],
            cwd=REPO_ROOT, capture_output=True, text=True, env=env)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["IMAGE"], "env-image")

    def test_tool_overlays_resolve_config(self):
        tool_base = self.write("tool-base.yaml", """
mode: both
depth:
  far_m: 20
lidar:
  marsim:
    polar_resolution: 2.0
""")
        tool_overlay = self.write("tool-overlay.yaml", """
mode: depth
depth:
  far_m: 10
""")
        logs = self.dir / "logs"
        base = self.write("base.yaml", """
profile: robokit
tools: [sensorsim]
log_dir: %s
sensorsim:
  pcd: /tmp/a.pcd
  config: %s
  overlays: [%s]
""" % (logs, tool_base, tool_overlay))
        result = self.run_cli(base)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        resolved = Path(values["CFG_SENSORSIM_CONFIG"])
        self.assertEqual(resolved.name, "sensorsim.resolved.yaml")
        self.assertTrue(resolved.is_file())
        merged = yaml.safe_load(resolved.read_text(encoding="utf-8"))
        self.assertEqual(merged["depth"]["far_m"], 10)
        self.assertEqual(
            merged["lidar"]["marsim"]["polar_resolution"], 2.0)
        self.assertEqual(values["CFG_SENSORSIM_MODE"], "depth")

    def test_tool_without_overlays_keeps_original(self):
        result = self.run_cli(self.base_config())
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(
            values["CFG_SENSORSIM_CONFIG"], str(self.sensor_config))

    def test_embedded_params_materialize(self):
        base = self.write("base.yaml", """
profile: robokit
tools: [sensorsim]
sensorsim:
  pcd: /tmp/a.pcd
  params:
    mode: depth
    depth:
      far_m: 12
""")
        result = self.run_cli(base)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        resolved = Path(values["CFG_SENSORSIM_CONFIG"])
        self.assertEqual(resolved.name, "sensorsim.resolved.yaml")
        self.assertTrue(resolved.is_file())
        merged = yaml.safe_load(resolved.read_text(encoding="utf-8"))
        self.assertEqual(merged["depth"]["far_m"], 12)
        self.assertEqual(values["CFG_SENSORSIM_MODE"], "depth")

    def test_embedded_params_reject_relative_paths(self):
        base = self.write("base.yaml", """
profile: robokit
tools: [sensorsim]
sensorsim:
  pcd: /tmp/a.pcd
  params:
    mode: depth
    lidar:
      marsim:
        pcd_path: relative.pcd
""")
        result = self.run_cli(base)
        self.assertEqual(result.returncode, 2)
        self.assertIn("tool_config_relative_path", result.stderr)

    def test_lidar_uses_sensorsim_params(self):
        base = self.write("base.yaml", """
profile: robokit
tools: [lidar]
lidar:
  pcd: /tmp/a.pcd
sensorsim:
  params:
    mode: lidar
""")
        result = self.run_cli(base)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertTrue(
            values["CFG_LIDAR_CONFIG"].endswith("sensorsim.resolved.yaml"))

    def test_rerun_profile_with_overlays_rejected(self):
        overlay = self.write("rerun-overlay.yaml", "rerun: {url: x}\n")
        base = self.write("rerun-base.yaml", """
profile: robokit
tools: [rerun]
rerun:
  config: example
  overlays: [%s]
""" % overlay)
        result = self.run_cli(base)
        self.assertEqual(result.returncode, 2)
        self.assertIn("rerun_overlays_require_host_file", result.stderr)

    def test_overlay_relative_paths_resolve_from_overlay_dir(self):
        base_dir = self.dir / "base"
        site_dir = self.dir / "site"
        base_dir.mkdir()
        site_dir.mkdir()
        (base_dir / "sensorsim.yaml").write_text(
            "mode: depth\n", encoding="utf-8")
        (site_dir / "sensorsim.yaml").write_text(
            "mode: lidar\n", encoding="utf-8")
        base = base_dir / "base.yaml"
        base.write_text("""
profile: robokit
tools: [sensorsim]
sensorsim:
  pcd: scene.pcd
  config: sensorsim.yaml
""", encoding="utf-8")
        overlay = site_dir / "site.yaml"
        overlay.write_text("""
sensorsim:
  config: sensorsim.yaml
""", encoding="utf-8")
        result = self.run_cli(base, "--overlay", overlay)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(
            values["CFG_SENSORSIM_CONFIG"],
            str(site_dir / "sensorsim.yaml"))
        self.assertEqual(values["CFG_SENSORSIM_MODE"], "lidar")
        self.assertEqual(
            values["CFG_SENSORSIM_PCD"], str(base_dir / "scene.pcd"))

    def test_tool_overlay_errors_are_friendly(self):
        base = self.write("base.yaml", """
profile: robokit
tools: [sensorsim]
sensorsim:
  pcd: /tmp/a.pcd
  config: %s
  overlays: [missing.yaml]
""" % self.sensor_config)
        result = self.run_cli(base)
        self.assertEqual(result.returncode, 2)
        self.assertIn("config_not_found", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_inert_lidar_extra_args_warns(self):
        base = self.write("base.yaml", """
profile: robokit
tools: [lidar]
lidar:
  pcd: /tmp/a.pcd
  config: %s
  extra_args: ["--x"]
""" % self.sensor_config)
        result = self.run_cli(base)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("extra_args", result.stderr)

    def test_extends_variant_as_config(self):
        base_dir = self.dir / "base"
        base_dir.mkdir()
        sensor = base_dir / "sensorsim.yaml"
        sensor.write_text("mode: depth\n", encoding="utf-8")
        base = base_dir / "base.yaml"
        base.write_text("""
profile: robokit
tools: [sensorsim]
sensorsim:
  pcd: /tmp/a.pcd
  config: sensorsim.yaml
""", encoding="utf-8")
        variant = self.dir / "variant.yaml"
        variant.write_text(
            "extends: base/base.yaml\n"
            "sensorsim: {backend: cuda}\n", encoding="utf-8")
        out_dir = self.dir / "resolved"
        result = self.run_cli(
            variant, "--resolved-out", out_dir)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = parse_assignments(result.stdout)
        self.assertEqual(values["CFG_SENSORSIM_BACKEND"], "cuda")
        self.assertEqual(values["CFG_SENSORSIM_CONFIG"], str(sensor))

        sources = json.loads(
            (out_dir / "run_config.sources.json").read_text(encoding="utf-8"))
        paths = [entry["path"] for entry in sources["sources"]]
        self.assertEqual(paths, [str(base), str(variant)])

    def test_existing_example_config_still_parses(self):
        result = self.run_cli(REPO_ROOT / "configs/base.yaml")
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
