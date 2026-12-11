"""Host launch fallback tests: backend priority, GPU probe and CPU container."""

import os
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

TOOLS_ROOT = Path(__file__).resolve().parent.parent
ROBOKIT = TOOLS_ROOT.parent.parent
RUN_SENSORSIM = ROBOKIT / "scripts" / "runtime" / "run_sensorsim.sh"
RUN_LIDAR = ROBOKIT / "scripts" / "runtime" / "run_lidar.sh"
STANDALONE = TOOLS_ROOT / "scripts" / "run.sh"
SENSOR_BACKEND = ROBOKIT / "scripts" / "lib" / "sensor_backend.py"
BOTH_CONFIG = TOOLS_ROOT / "tests" / "data" / "sensors" / "both.yaml"
FLAT_CONFIG = TOOLS_ROOT / "tests" / "data" / "marsim_params.yaml"


def fake_docker_script():
    return """#!/bin/bash
printf '%s\\n' "$*" >> "$FAKE_DOCKER_LOG"
if [ "$1" = "info" ] || [ "$1" = "image" ]; then
    exit 0
fi
if [ "$1" = "container" ]; then
    exit 1
fi
if [ "$1" = "run" ]; then
    case " $* " in
        *sensor_cuda_probe*)
            if [ "${FAKE_PROBE_EXIT:-0}" -ne 0 ]; then
                echo "${FAKE_PROBE_ERROR:-probe unavailable}" >&2
                exit "${FAKE_PROBE_EXIT}"
            fi
            exit 0
            ;;
    esac
    if [ "${FAKE_RUN_EXIT_ONCE:-0}" = "1" ] && \
       ! grep -q FAKE_ONCE "$FAKE_DOCKER_LOG"; then
        echo FAKE_ONCE >> "$FAKE_DOCKER_LOG"
        echo "${FAKE_RUN_ERROR:-run failed}" >&2
        exit 125
    fi
    if [ "${FAKE_RUN_EXIT:-0}" -ne 0 ]; then
        echo "${FAKE_RUN_ERROR:-run failed}" >&2
        exit "${FAKE_RUN_EXIT}"
    fi
    exit 0
fi
exit 0
"""


class BackendParserTest(unittest.TestCase):
    def run_parser(self, config, *args):
        return subprocess.run(
            [sys.executable, str(SENSOR_BACKEND), str(config), *args],
            capture_output=True, text=True, timeout=30)

    def parse_values(self, result):
        values = {}
        for line in result.stdout.splitlines():
            if "=" in line:
                key, value = line.split("=", 1)
                values[key] = value
        return values

    def test_yaml_then_cli_priority(self):
        with tempfile.TemporaryDirectory() as temp:
            config = Path(temp) / "sensor.yaml"
            data = yaml.safe_load(BOTH_CONFIG.read_text(encoding="utf-8"))
            data["compute"] = {"backend": "cuda", "device_id": 1}
            config.write_text(yaml.safe_dump(data), encoding="utf-8")
            result = self.run_parser(config)
            self.assertEqual(result.returncode, 0, result.stderr)
            values = self.parse_values(result)
            self.assertEqual(values["SENSOR_BACKEND"], "cuda")
            self.assertEqual(values["SENSOR_CUDA_DEVICE"], "1")
            self.assertEqual(values["SENSOR_NEEDS_GPU"], "1")

            result = self.run_parser(config, "--backend", "cpu",
                                     "--cuda-device", "2")
            values = self.parse_values(result)
            self.assertEqual(values["SENSOR_BACKEND"], "cpu")
            self.assertEqual(values["SENSOR_CUDA_DEVICE"], "2")
            self.assertEqual(values["SENSOR_NEEDS_GPU"], "0")

    def test_flat_config_defaults(self):
        result = self.run_parser(FLAT_CONFIG, "--prefix", "LIDAR")
        self.assertEqual(result.returncode, 0, result.stderr)
        values = self.parse_values(result)
        self.assertEqual(values["LIDAR_BACKEND"], "auto")
        self.assertEqual(values["LIDAR_CUDA_DEVICE"], "0")
        self.assertEqual(values["LIDAR_NEEDS_GPU"], "1")
        self.assertEqual(values["SENSORSIM_MODE"], "lidar")

    def test_invalid_values_rejected(self):
        for args in (["--backend", "gpu"], ["--cuda-device", "-1"],
                     ["--cuda-device", "0.5"],
                     ["--cuda-device", "2147483648"]):
            result = self.run_parser(BOTH_CONFIG, *args)
            self.assertNotEqual(result.returncode, 0, args)


class LaunchFallbackTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.bin = self.directory / "bin"
        self.bin.mkdir()
        docker = self.bin / "docker"
        docker.write_text(fake_docker_script(), encoding="utf-8")
        docker.chmod(docker.stat().st_mode | stat.S_IEXEC)
        self.log = self.directory / "docker.log"
        self.scene = self.directory / "scene.pcd"
        self.scene.write_bytes(b"pcd")

    def env(self, **overrides):
        env = dict(os.environ)
        env["PATH"] = str(self.bin) + os.pathsep + env.get("PATH", "")
        env["FAKE_DOCKER_LOG"] = str(self.log)
        env.pop("DISPLAY", None)
        for key in list(env):
            if key.startswith(("SENSOR_", "LIDAR_")):
                env.pop(key)
        env.update(overrides)
        return env

    def run_script(self, command, **overrides):
        if isinstance(command, (list, tuple)):
            argv = ["bash"] + [str(part) for part in command]
        else:
            argv = ["bash", str(command)]
        return subprocess.run(
            argv, capture_output=True, text=True, timeout=60,
            env=self.env(**overrides))

    def docker_log(self):
        return self.log.read_text(encoding="utf-8") if self.log.exists() else ""

    def server_runs(self):
        return [line for line in self.docker_log().splitlines()
                if "sensor_cuda_probe" not in line and line.startswith("run ")]

    def sensor_args(self, *extra):
        return [str(RUN_SENSORSIM), "--pcd", str(self.scene),
                "--config", str(BOTH_CONFIG), *extra]

    def port_env(self):
        return {"SENSOR_POSE_PORT": "21000", "SENSOR_CLOUD_PORT": "21001",
                "SENSOR_DEPTH_PORT": "21002",
                "LIDAR_POSE_PORT": "21200", "LIDAR_CLOUD_PORT": "21201"}

    def test_cpu_backend_skips_probe_and_gpu(self):
        result = self.run_script(self.sensor_args("--backend", "cpu"),
                                 **self.port_env())
        self.assertEqual(result.returncode, 0, result.stderr)
        log = self.docker_log()
        self.assertNotIn("sensor_cuda_probe", log)
        self.assertIn("--runtime=runc", log)
        self.assertIn("NVIDIA_VISIBLE_DEVICES=void", log)
        self.assertIn("SENSOR_BACKEND=cpu", log)
        self.assertNotIn("--gpus all", log)

    def test_auto_probe_unavailable_uses_cpu_container(self):
        result = self.run_script(self.sensor_args(), FAKE_PROBE_EXIT="10",
                                 **self.port_env())
        self.assertEqual(result.returncode, 0, result.stderr)
        log = self.docker_log()
        self.assertIn("sensor_cuda_probe", log)
        runs = self.server_runs()
        self.assertEqual(len(runs), 1)
        self.assertIn("--runtime=runc", runs[0])
        self.assertNotIn("--gpus all", runs[0])

    def test_auto_probe_success_uses_gpu(self):
        result = self.run_script(self.sensor_args(), **self.port_env())
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("--gpus all", self.docker_log())

    def test_strict_cuda_probe_failure_fails_before_start(self):
        result = self.run_script(self.sensor_args("--backend", "cuda"),
                                 FAKE_PROBE_EXIT="10", **self.port_env())
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.server_runs(), [])

    def test_yaml_cuda_overridden_by_cpu_cli(self):
        data = yaml.safe_load(BOTH_CONFIG.read_text(encoding="utf-8"))
        data["compute"] = {"backend": "cuda", "device_id": 1}
        config = self.directory / "both_cuda.yaml"
        config.write_text(yaml.safe_dump(data), encoding="utf-8")
        result = self.run_script([
            str(RUN_SENSORSIM), "--pcd", str(self.scene),
            "--config", str(config), "--backend", "cpu"], **self.port_env())
        self.assertEqual(result.returncode, 0, result.stderr)
        log = self.docker_log()
        self.assertNotIn("sensor_cuda_probe", log)
        self.assertIn("SENSOR_BACKEND=cpu", log)

    def test_auto_gpu_injection_failure_retries_once(self):
        result = self.run_script(
            self.sensor_args(), FAKE_RUN_EXIT_ONCE="1",
            FAKE_RUN_ERROR="could not select device driver with capabilities: [[gpu]]",
            **self.port_env())
        self.assertEqual(result.returncode, 0, result.stderr)
        runs = self.server_runs()
        self.assertEqual(len(runs), 2, runs)
        self.assertIn("--gpus all", runs[0])
        self.assertIn("--runtime=runc", runs[1])

    def test_auto_gpu_injection_failure_retries_once_detached(self):
        result = self.run_script(
            self.sensor_args("--detach"), FAKE_RUN_EXIT_ONCE="1",
            FAKE_RUN_ERROR="could not select device driver with capabilities: [[gpu]]",
            **self.port_env())
        self.assertEqual(result.returncode, 0, result.stderr)
        runs = self.server_runs()
        self.assertEqual(len(runs), 2, runs)
        self.assertTrue(runs[0].startswith("run -d"), runs[0])
        self.assertIn("--runtime=runc", runs[1])

    def test_non_gpu_start_failure_is_not_retried(self):
        result = self.run_script(
            self.sensor_args(), FAKE_RUN_EXIT="125",
            FAKE_RUN_ERROR="port is already allocated", **self.port_env())
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(len(self.server_runs()), 1)

    def test_standalone_legacy_cpu_backend(self):
        result = self.run_script([
            str(STANDALONE), "--params", str(FLAT_CONFIG),
            "--backend", "cpu", str(self.scene)], **self.port_env())
        self.assertEqual(result.returncode, 0, result.stderr)
        log = self.docker_log()
        self.assertNotIn("sensor_cuda_probe", log)
        self.assertIn("LIDAR_BACKEND=cpu", log)
        self.assertIn("--runtime=runc", log)

    def test_lidar_cpu_backend(self):
        result = self.run_script([str(RUN_LIDAR), "--pcd", str(self.scene),
                                  "--config", str(FLAT_CONFIG),
                                  "--backend", "cpu"], **self.port_env())
        self.assertEqual(result.returncode, 0, result.stderr)
        log = self.docker_log()
        self.assertNotIn("sensor_cuda_probe", log)
        self.assertIn("LIDAR_BACKEND=cpu", log)
        self.assertIn("--runtime=runc", log)


if __name__ == "__main__":
    unittest.main()
