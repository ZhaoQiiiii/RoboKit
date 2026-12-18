"""Runtime-fallback server test.

The fault binary's injected CUDA factory fails on its second LiDAR request.
The engine must fall back to CPU, emit exactly one frame for that request,
keep frame_seq contiguous, preserve pose_seq / timestamps, and keep the
GENERAL_360 pattern sequence identical to a pure-CPU server (the pattern is
generated once per request, so a retry does not advance the RNG).
"""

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

from sensor_protocol import encode_pose_header, receive_message
from tcp_protocol import encode_message

ROOT = Path(__file__).resolve().parent.parent
FAULT_BINARY = Path(os.environ.get(
    "SERVER_BACKEND_FAULT_BINARY",
    str(ROOT / "build" / "server_backend_fault_test")))
CPU_BINARY = Path(os.environ.get(
    "SENSOR_SIM_BINARY", str(ROOT / "build" / "sensor_sim_tcp")))
SCENE = ROOT / "tests" / "data" / "depth_scenes" / "lidar_compare.pcd"
CONFIG = ROOT / "tests" / "data" / "sensors" / "fault_lidar.yaml"


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def pose_header(seq, stamp_sec):
    return encode_pose_header(
        seq=seq, position=[0.0, 0.0, 0.0],
        orientation_xyzw=[0.0, 0.0, 0.0, 1.0],
        stamp_sec=stamp_sec, stamp_nsec=seq, world_frame="world",
        body_frame="base_link")


class Server:
    def __init__(self, binary, extra_args):
        self.binary = binary
        self.extra_args = extra_args
        self.pose_port = free_port()
        self.cloud_port = free_port()
        self.process = None
        self.output = []
        self.lock = threading.Lock()
        self.reader = None

    def start(self):
        self.process = subprocess.Popen(
            [
                str(self.binary),
                "--pcd_file", str(SCENE),
                "--config_file", str(CONFIG),
                "--host", "127.0.0.1",
                "--pose_port", str(self.pose_port),
                "--cloud_port", str(self.cloud_port),
                *self.extra_args,
            ],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()
        self.wait_for("cloud listening")
        return self

    def _read(self):
        for line in self.process.stdout:
            with self.lock:
                self.output.append(line)

    def text(self):
        with self.lock:
            return "".join(self.output)

    def wait_for(self, marker, timeout=15.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if marker in self.text():
                return
            if self.process.poll() is not None:
                raise AssertionError("server exited:\n" + self.text())
            time.sleep(0.02)
        raise AssertionError("timeout waiting for %r:\n%s" %
                             (marker, self.text()))

    def stop(self):
        if self.process is not None and self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        if self.reader is not None and self.reader.is_alive():
            self.reader.join(timeout=1)
        if self.process is not None and self.process.stdout is not None:
            self.process.stdout.close()
        return self.process.returncode if self.process is not None else None


def collect_frames(binary, extra_args):
    server = Server(binary, extra_args).start()
    try:
        cloud = socket.create_connection(("127.0.0.1", server.cloud_port),
                                         timeout=5)
        pose = socket.create_connection(("127.0.0.1", server.pose_port),
                                        timeout=5)
        cloud.settimeout(8.0)
        time.sleep(0.2)  # let the accept loop mark the cloud as connected
        frames = []
        for index, seq in enumerate((10, 11, 12)):
            pose.sendall(encode_message(pose_header(seq, 100 + index)))
            header, payload = receive_message(cloud)
            points = np.frombuffer(payload, dtype="<f4").reshape(-1, 4)
            frames.append((header, points))
        cloud.close()
        pose.close()
        return frames, server.text(), server.stop()
    finally:
        server.stop()


class BackendFallbackServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        for binary in (FAULT_BINARY, CPU_BINARY):
            if not binary.is_file():
                raise AssertionError("缺少 binary: %s" % binary)
        if not SCENE.is_file():
            subprocess.run(
                [sys.executable, str(ROOT / "tests" / "make_depth_scene.py")],
                check=True)

    def test_fallback_keeps_one_frame_and_cpu_pattern_sequence(self):
        fault_frames, fault_log, fault_status = collect_frames(FAULT_BINARY, [])
        cpu_frames, _, cpu_status = collect_frames(
            CPU_BINARY, ["--backend", "cpu"])
        self.assertIn(fault_status, (0, -signal.SIGTERM))
        self.assertIn(cpu_status, (0, -signal.SIGTERM))

        self.assertIn("stage=render", fault_log)
        self.assertIn("selected=cpu", fault_log)

        for index, (frame, cpu_frame) in enumerate(zip(fault_frames,
                                                       cpu_frames)):
            header, points = frame
            cpu_header, cpu_points = cpu_frame
            self.assertEqual(header["frame_seq"], index + 1)
            self.assertEqual(header["pose_seq"], 10 + index)
            self.assertEqual(header["stamp_sec"], 100 + index)
            self.assertEqual(header["stamp_nsec"], 10 + index)
            self.assertEqual(header["point_count"], cpu_header["point_count"])
            self.assertGreater(header["point_count"], 0)
            np.testing.assert_allclose(points, cpu_points, atol=1e-3,
                                       err_msg="request %d" % (index + 1))

    def test_fatal_error_exits_cleanly_within_5s(self):
        server = Server(FAULT_BINARY, ["--fault", "fatal"]).start()
        try:
            cloud = socket.create_connection(
                ("127.0.0.1", server.cloud_port), timeout=5)
            pose = socket.create_connection(
                ("127.0.0.1", server.pose_port), timeout=5)
            cloud.settimeout(8.0)
            time.sleep(0.2)
            pose.sendall(encode_message(pose_header(10, 100)))
            receive_message(cloud)
            pose.sendall(encode_message(pose_header(11, 101)))
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                if server.process.poll() is not None:
                    break
                time.sleep(0.02)
            self.assertIsNotNone(server.process.poll(),
                                 "server did not exit after a fatal render")
            self.assertNotEqual(server.process.returncode, 0)
            self.assertNotIn("terminate called", server.text())
            self.assertIn("运行时错误", server.text())
            cloud.close()
            pose.close()
        finally:
            server.stop()


if __name__ == "__main__":
    unittest.main()
