"""End-to-end TCP tests for sensor_sim_tcp (version 2 depth/cloud)."""

import os
import signal
import socket
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path

import numpy as np
import yaml

from sensor_protocol import encode_pose_header, receive_message
from tcp_protocol import encode_message

ROOT = Path(__file__).resolve().parent.parent
BINARY = Path(os.environ.get("SENSOR_SIM_BINARY",
                             str(ROOT / "build" / "sensor_sim_tcp")))
SCENE = ROOT / "tests" / "data" / "depth_scenes" / "server_wall.pcd"
PLY_SCENE = SCENE.with_suffix(".ply")
CONFIG_BOTH = ROOT / "tests" / "data" / "sensors" / "both.yaml"
CONFIG_DEPTH = ROOT / "tests" / "data" / "sensors" / "depth_only.yaml"
CONFIG_FAST = ROOT / "tests" / "data" / "sensors" / "server_fast.yaml"
CONFIG_BOTH_CUDA = ROOT / "tests" / "data" / "sensors" / "both_cuda.yaml"
WORLD = "world"
BODY = "base_link"


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def send_pose(sock, seq, x=0.0, y=0.0, z=0.0, stamp_sec=1,
              stamp_nsec=0):
    header = encode_pose_header(
        seq=seq, position=[x, y, z], orientation_xyzw=[0.0, 0.0, 0.0, 1.0],
        stamp_sec=stamp_sec, stamp_nsec=stamp_nsec,
        world_frame=WORLD, body_frame=BODY)
    sock.sendall(encode_message(header))


def receive_until(sock, predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise AssertionError("timeout waiting for matching frame")
        sock.settimeout(min(remaining, 5.0))
        header, payload = receive_message(sock)
        if predicate(header):
            return header, payload


def depth_array(header, payload):
    return np.frombuffer(payload, dtype="<f4").reshape(
        int(header["height"]), int(header["width"]))


def cloud_array(header, payload):
    return np.frombuffer(payload, dtype="<f4").reshape(
        int(header["point_count"]), 4)


def config_mode(path):
    with open(path, "r", encoding="utf-8") as handle:
        return yaml.safe_load(handle)["mode"]


class Server:
    def __init__(self, config, scene=SCENE, ports=None, backend="cpu"):
        self.config = Path(config)
        self.scene = Path(scene)
        self.backend = backend
        self.mode = config_mode(self.config)
        self.pose_port, self.cloud_port, self.depth_port = (
            ports or (free_port(), free_port(), free_port()))
        self.process = None
        self.output = []
        self.output_lock = threading.Lock()
        self.reader = None

    def start(self):
        self.process = subprocess.Popen(
            [
                str(BINARY),
                "--pcd_file", str(self.scene),
                "--config_file", str(self.config),
                "--host", "127.0.0.1",
                "--pose_port", str(self.pose_port),
                "--cloud_port", str(self.cloud_port),
                "--depth_port", str(self.depth_port),
                "--backend", self.backend,
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        self.reader = threading.Thread(target=self._read_output, daemon=True)
        self.reader.start()
        self.wait_for("pose listening")
        if self.mode in ("lidar", "both"):
            self.wait_for("cloud listening")
        if self.mode in ("depth", "both"):
            self.wait_for("depth listening")
        return self

    def _read_output(self):
        assert self.process is not None
        for line in self.process.stdout:
            with self.output_lock:
                self.output.append(line)

    def text(self):
        with self.output_lock:
            return "".join(self.output)

    def wait_for(self, marker, timeout=30.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if marker in self.text():
                return
            if self.process.poll() is not None:
                raise AssertionError("server exited:\n" + self.text())
            time.sleep(0.02)
        raise AssertionError("timeout waiting for %r:\n%s" % (
            marker, self.text()))

    def connect(self, port):
        sock = socket.create_connection(("127.0.0.1", port), timeout=5)
        sock.settimeout(5.0)
        return sock

    def stop(self, sig=signal.SIGTERM):
        if self.process is None:
            return None
        if self.process.poll() is None:
            self.process.send_signal(sig)
            try:
                self.process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        if self.reader is not None and self.reader.is_alive():
            self.reader.join(timeout=1)
        if self.process.stdout is not None:
            try:
                self.process.stdout.close()
            except OSError:
                pass
        return self.process.returncode

    def __enter__(self):
        return self.start()

    def __exit__(self, exc_type, exc, traceback):
        status = self.stop()
        if exc_type is None and status not in (0, -signal.SIGTERM):
            raise AssertionError("server exited with %r:\n%s" % (
                status, self.text()))


class SensorServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not BINARY.is_file():
            raise AssertionError(
                "缺少 sensor_sim_tcp: %s（先构建 SensorSim）" % BINARY)
        if not SCENE.is_file() or not PLY_SCENE.is_file():
            subprocess.run(
                [sys.executable, str(ROOT / "tests" / "make_depth_scene.py")],
                check=True)

    def test_depth_only_without_cloud_consumer(self):
        with Server(CONFIG_DEPTH) as server:
            depth_sock = server.connect(server.depth_port)
            self.addCleanup(depth_sock.close)
            pose_sock = server.connect(server.pose_port)
            self.addCleanup(pose_sock.close)

            send_pose(pose_sock, seq=1)
            header, payload = receive_until(
                depth_sock, lambda h: h["pose_seq"] == 1)
            self.assertEqual(header["type"], "depth")
            self.assertEqual(header["sensor_id"], "depth_camera")
            self.assertEqual(header["width"], 160)
            self.assertEqual(header["height"], 96)
            depth = depth_array(header, payload)
            self.assertEqual(depth.shape, (96, 160))
            self.assertAlmostEqual(float(depth[47, 79]), 3.0, delta=0.05)

    def test_both_with_single_output_first(self):
        with Server(CONFIG_BOTH) as server:
            depth_sock = server.connect(server.depth_port)
            self.addCleanup(depth_sock.close)
            pose_sock = server.connect(server.pose_port)
            self.addCleanup(pose_sock.close)

            send_pose(pose_sock, seq=1)
            depth_header, depth_payload = receive_until(
                depth_sock, lambda h: h["pose_seq"] == 1)
            self.assertAlmostEqual(
                float(depth_array(depth_header, depth_payload)[47, 79]),
                3.0, delta=0.05)

            cloud_sock = server.connect(server.cloud_port)
            self.addCleanup(cloud_sock.close)
            send_pose(pose_sock, seq=2)
            cloud_header, cloud_payload = receive_until(
                cloud_sock, lambda h: h["pose_seq"] == 2)
            self.assertEqual(cloud_header["type"], "cloud")
            self.assertEqual(cloud_header["sensor_id"], "lidar")
            self.assertEqual(cloud_header["frame_id"], "world")
            points = cloud_array(cloud_header, cloud_payload)
            self.assertGreater(len(points), 0)
            self.assertTrue(np.isfinite(points).all())

            depth_header, depth_payload = receive_until(
                depth_sock, lambda h: h["pose_seq"] == 2)
            self.assertAlmostEqual(
                float(depth_array(depth_header, depth_payload)[47, 79]),
                3.0, delta=0.05)

    def test_ply_scene_uses_both_renderers(self):
        with Server(CONFIG_BOTH, scene=PLY_SCENE) as server:
            depth_sock = server.connect(server.depth_port)
            self.addCleanup(depth_sock.close)
            cloud_sock = server.connect(server.cloud_port)
            self.addCleanup(cloud_sock.close)
            pose_sock = server.connect(server.pose_port)
            self.addCleanup(pose_sock.close)

            send_pose(pose_sock, seq=1)
            depth_header, depth_payload = receive_until(
                depth_sock, lambda h: h["pose_seq"] == 1)
            self.assertAlmostEqual(
                float(depth_array(depth_header, depth_payload)[47, 79]),
                3.0, delta=0.05)
            cloud_header, cloud_payload = receive_until(
                cloud_sock, lambda h: h["pose_seq"] == 1)
            points = cloud_array(cloud_header, cloud_payload)
            self.assertGreater(len(points), 0)
            self.assertTrue(np.isfinite(points).all())

    def test_pose_metadata_is_preserved(self):
        with Server(CONFIG_BOTH) as server:
            depth_sock = server.connect(server.depth_port)
            self.addCleanup(depth_sock.close)
            cloud_sock = server.connect(server.cloud_port)
            self.addCleanup(cloud_sock.close)
            pose_sock = server.connect(server.pose_port)
            self.addCleanup(pose_sock.close)

            send_pose(pose_sock, seq=42, stamp_sec=123, stamp_nsec=456)
            depth_header, _ = receive_until(
                depth_sock, lambda h: h["pose_seq"] == 42)
            cloud_header, _ = receive_until(
                cloud_sock, lambda h: h["pose_seq"] == 42)
            for header in (depth_header, cloud_header):
                self.assertEqual(header["pose_seq"], 42)
                self.assertEqual(header["stamp_sec"], 123)
                self.assertEqual(header["stamp_nsec"], 456)

    def test_blocked_cloud_receiver_does_not_stop_depth(self):
        with Server(CONFIG_FAST) as server:
            cloud_sock = server.connect(server.cloud_port)
            self.addCleanup(cloud_sock.close)
            cloud_sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)
            depth_sock = server.connect(server.depth_port)
            self.addCleanup(depth_sock.close)
            pose_sock = server.connect(server.pose_port)
            self.addCleanup(pose_sock.close)

            send_pose(pose_sock, seq=7)
            sequences = []
            for _ in range(5):
                header, _ = receive_until(
                    depth_sock, lambda h: h["pose_seq"] == 7)
                sequences.append(header["frame_seq"])
            self.assertEqual(len(set(sequences)), 5)
            self.assertEqual(sequences, sorted(sequences))

    def test_reconnect_uses_new_pose(self):
        with Server(CONFIG_FAST) as server:
            pose_sock = server.connect(server.pose_port)
            self.addCleanup(pose_sock.close)
            depth_sock = server.connect(server.depth_port)
            send_pose(pose_sock, seq=1, stamp_sec=1)
            receive_until(depth_sock, lambda h: h["pose_seq"] == 1)
            depth_sock.close()
            time.sleep(0.3)

            depth_sock = server.connect(server.depth_port)
            self.addCleanup(depth_sock.close)
            send_pose(pose_sock, seq=2, stamp_sec=2)
            header, _ = receive_until(depth_sock, lambda h: h["pose_seq"] == 2,
                                      timeout=5.0)
            self.assertEqual(header["stamp_sec"], 2)

    def test_alternating_renders_keep_geometry(self):
        with Server(CONFIG_FAST) as server:
            depth_sock = server.connect(server.depth_port)
            self.addCleanup(depth_sock.close)
            cloud_sock = server.connect(server.cloud_port)
            self.addCleanup(cloud_sock.close)
            pose_sock = server.connect(server.pose_port)
            self.addCleanup(pose_sock.close)

            for index in range(100):
                sequence = 1000 + index
                y = 2.0 if index % 2 else 0.0
                expected_depth = 5.0 if index % 2 else 3.0
                send_pose(pose_sock, seq=sequence, y=y)
                depth_header, depth_payload = receive_until(
                    depth_sock, lambda h, s=sequence: h["pose_seq"] == s,
                    timeout=15.0)
                depth = depth_array(depth_header, depth_payload)
                self.assertAlmostEqual(float(depth[47, 79]), expected_depth,
                                       delta=0.05, msg="iteration %d" % index)

                cloud_header, cloud_payload = receive_until(
                    cloud_sock, lambda h, s=sequence: h["pose_seq"] == s,
                    timeout=15.0)
                points = cloud_array(cloud_header, cloud_payload)
                self.assertGreater(len(points), 0)
                self.assertTrue(np.isfinite(points).all())
                sensor = np.array([0.0, y, 0.0], dtype=np.float32)
                distances = np.linalg.norm(points[:, :3] - sensor, axis=1)
                self.assertGreater(float(distances.min()), 0.05)
                self.assertLessEqual(float(distances.max()), 10.5)

    def test_sigterm_and_port_rebind(self):
        server = Server(CONFIG_DEPTH)
        server.start()
        ports = (server.pose_port, server.cloud_port, server.depth_port)
        status = server.stop()
        self.assertIn(status, (0, -signal.SIGTERM))

        replacement = Server(CONFIG_DEPTH, ports=ports)
        try:
            replacement.start()
        finally:
            replacement.stop()

    def test_cli_overrides_yaml(self):
        # The YAML requests cuda; the explicit CLI flag must win and the CPU
        # path must not touch CUDA at all.
        with Server(CONFIG_BOTH_CUDA, backend="cpu") as server:
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                if "requested=cpu selected=cpu" in server.text():
                    break
                time.sleep(0.02)
            self.assertIn("requested=cpu selected=cpu", server.text())

    def test_cli_invalid_device(self):
        result = subprocess.run(
            [
                str(BINARY),
                "--pcd_file", str(SCENE),
                "--config_file", str(CONFIG_DEPTH),
                "--pose_port", str(free_port()),
                "--depth_port", str(free_port()),
                "--backend", "cpu",
                "--cuda-device", "-1",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=30,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("device_id", result.stdout)

    def test_initialization_failure_is_readable(self):
        result = subprocess.run(
            [
                str(BINARY),
                "--pcd_file", str(ROOT / "tests" / "data" / "does_not_exist.pcd"),
                "--config_file", str(CONFIG_DEPTH),
                "--pose_port", str(free_port()),
                "--depth_port", str(free_port()),
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=30,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("PCD", result.stdout)


if __name__ == "__main__":
    unittest.main()
