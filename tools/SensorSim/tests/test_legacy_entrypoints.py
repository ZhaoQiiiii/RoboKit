"""Legacy LidarRender entrypoint compatibility checks after the SensorSim move.

The legacy directory keeps only thin launchers. The migrated tree must still
build the version 1 renderer, keep the old defaults, and speak the old wire
format unchanged.
"""

import json
import os
import socket
import struct
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path

TOOLS_ROOT = Path(__file__).resolve().parent.parent
LEGACY_ROOT = TOOLS_ROOT.parent / "LidarRender"
ROBOKIT_ROOT = TOOLS_ROOT.parent.parent
BINARY = Path(os.environ.get("LIDAR_RENDER_BINARY",
                             str(TOOLS_ROOT / "build" / "lidar_render_tcp")))
CONFIG = ROBOKIT_ROOT / "configs" / "sensorsim.yaml"
FLAT_CONFIG = TOOLS_ROOT / "tests" / "data" / "marsim_params.yaml"
PCD = TOOLS_ROOT / "tests" / "data" / "small_map.pcd"


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def pose_header(seq=1, stamp_sec=1, stamp_nsec=0, z=0.5):
    return {
        "version": 1,
        "type": "pose",
        "seq": seq,
        "stamp_sec": stamp_sec,
        "stamp_nsec": stamp_nsec,
        "position": [0.0, 0.0, z],
        "orientation": [0.0, 0.0, 0.0, 1.0],
    }


class LegacyLayoutTest(unittest.TestCase):
    def test_migrated_source_tree_exists(self):
        for relative in ("src", "runtime", "marsim_render", "config", "tests"):
            self.assertTrue((TOOLS_ROOT / relative).is_dir(), relative)
        for relative in ("CMakeLists.txt", "README-SOURCE.md", "README.md"):
            self.assertTrue((TOOLS_ROOT / relative).is_file(), relative)
        self.assertTrue((LEGACY_ROOT / "scripts" / "run.sh").is_file())
        self.assertTrue((LEGACY_ROOT / "scripts" / "build.sh").is_file())
        self.assertTrue((LEGACY_ROOT / "scripts" / "stop.sh").is_file())
        self.assertTrue((LEGACY_ROOT / "README.md").is_file())

    def test_legacy_scripts_help(self):
        for name in ("run.sh", "build.sh", "stop.sh"):
            result = subprocess.run(
                ["bash", str(LEGACY_ROOT / "scripts" / name), "--help"],
                capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 0, "%s --help:\n%s" % (
                name, result.stderr))
            self.assertIn("用法", result.stdout + result.stderr)

    def test_legacy_config_and_defaults_unchanged(self):
        import yaml

        config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
        params = config["lidar"]["marsim"]
        self.assertEqual(params["lidar_type"], 3)
        self.assertEqual(params["sensing_rate"], 10)
        self.assertEqual(params["sensing_horizon"], 10.0)
        self.assertAlmostEqual(params["polar_resolution"], 0.2)
        self.assertAlmostEqual(params["vertical_fov"], 105.0)
        self.assertNotIn("config", config["lidar"])

        flat = yaml.safe_load(FLAT_CONFIG.read_text(encoding="utf-8"))
        self.assertEqual(flat["lidar_type"], 3)
        self.assertEqual(flat["sensing_rate"], 10)

        run_script = (TOOLS_ROOT / "scripts" / "run.sh").read_text(encoding="utf-8")
        for expected in ("/super/sim/cloud_registered", "/super/sim/global_pc",
                         "/super/sim/lidar_slam/odom", "19082", "19083", "world"):
            self.assertIn(expected, run_script)

        bridge = (TOOLS_ROOT / "runtime" / "lidar_ros_bridge.py").read_text(
            encoding="utf-8")
        for expected in ('"/super/sim/cloud_registered"', '"/super/sim/global_pc"',
                         '"/super/sim/lidar_slam/odom"', "19082", "19083"):
            self.assertIn(expected, bridge)


class LegacyWireCompatibilityTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not BINARY.is_file():
            raise AssertionError(
                "缺少 legacy binary: %s（先构建 SensorSim）" % BINARY)
        sys.path.insert(0, str(TOOLS_ROOT / "runtime"))
        if not PCD.is_file():
            subprocess.run([sys.executable, str(TOOLS_ROOT / "tests" /
                                            "make_small_map.py")], check=True)
        cls.pose_port = free_port()
        cls.cloud_port = free_port()
        command = [
            str(BINARY),
            "--pcd_file", str(PCD),
            "--config_file", str(CONFIG),
            "--host", "127.0.0.1",
            "--pose_port", str(cls.pose_port),
            "--cloud_port", str(cls.cloud_port),
            "--frame_id", "world",
        ]
        if not os.environ.get("DISPLAY"):
            command = ["xvfb-run", "-a"] + command
        cls.process = subprocess.Popen(
            command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        cls.output = []
        cls.output_lock = threading.Lock()
        cls.reader = threading.Thread(target=cls._read_output, daemon=True)
        cls.reader.start()
        cls._wait_for("cloud listening")

    @classmethod
    def _read_output(cls):
        for line in cls.process.stdout:
            with cls.output_lock:
                cls.output.append(line)

    @classmethod
    def _output_text(cls):
        with cls.output_lock:
            return "".join(cls.output)

    @classmethod
    def _wait_for(cls, marker, timeout=30.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            text = cls._output_text()
            if marker in text:
                return
            if cls.process.poll() is not None:
                raise AssertionError("renderer exited:\n" + text)
            time.sleep(0.05)
        raise AssertionError("timeout waiting for %r:\n%s" % (marker, cls._output_text()))

    @classmethod
    def tearDownClass(cls):
        if cls.process.poll() is None:
            cls.process.terminate()
            try:
                cls.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                cls.process.kill()
                cls.process.wait(timeout=5)
        if cls.reader.is_alive():
            cls.reader.join(timeout=1)
        if cls.process.stdout is not None:
            cls.process.stdout.close()

    def test_cloud_keeps_version1_xyzi_world_frame(self):
        from tcp_protocol import encode_message, receive_message

        cloud_socket = socket.create_connection(
            ("127.0.0.1", self.cloud_port), timeout=10)
        self.addCleanup(cloud_socket.close)
        pose_socket = socket.create_connection(
            ("127.0.0.1", self.pose_port), timeout=10)
        self.addCleanup(pose_socket.close)

        pose_socket.sendall(encode_message(pose_header()))
        header, payload = receive_message(cloud_socket)

        self.assertEqual(header["version"], 1)
        self.assertEqual(header["type"], "cloud")
        self.assertEqual(header["frame_id"], "world")
        self.assertGreater(header["point_count"], 0)
        self.assertEqual(header["point_bytes"], header["point_count"] * 16)
        self.assertEqual(len(payload), header["point_bytes"])
        points = struct.unpack("<%df" % (len(payload) // 4), payload)
        self.assertEqual(len(points) % 4, 0)
        self.assertTrue(all(value == value and abs(value) != float("inf")
                            for value in points))


if __name__ == "__main__":
    unittest.main()
