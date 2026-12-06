"""ROS-free SensorClient tests against the real sensor_sim_tcp server."""

import os
import subprocess
import sys
import threading
import unittest
from pathlib import Path

import numpy as np

from sensor_client import SensorClient, receive_timeout_seconds
from test_sensor_server import (
    BINARY,
    CONFIG_BOTH,
    CONFIG_DEPTH,
    SCENE,
    Server,
    free_port,
    receive_until,
    send_pose,
)

ROOT = Path(__file__).resolve().parent.parent
RUNTIME = ROOT / "runtime"


class SensorClientTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not BINARY.is_file():
            raise AssertionError("缺少 sensor_sim_tcp: %s" % BINARY)
        if not os.environ.get("DISPLAY"):
            raise AssertionError("需要 DISPLAY；请使用 Xvfb 运行图形测试")
        if not SCENE.is_file():
            subprocess.run(
                [sys.executable, str(ROOT / "tests" / "make_depth_scene.py")],
                check=True)

    def client_for(self, server):
        client = SensorClient(
            "127.0.0.1", server.pose_port,
            cloud_port=server.cloud_port, depth_port=server.depth_port)
        self.addCleanup(client.close)
        return client

    def test_depth_and_cloud_roundtrip(self):
        with Server(CONFIG_BOTH) as server:
            client = self.client_for(server)
            sequence = client.send_pose([0.0, 0.0, 0.0],
                                        [0.0, 0.0, 0.0, 1.0], 11, 22)
            self.assertEqual(sequence, 1)

            depth_header, depth = client.receive_depth(10.0)
            self.assertEqual(depth_header["type"], "depth")
            self.assertEqual(depth_header["pose_seq"], sequence)
            self.assertEqual(depth_header["stamp_sec"], 11)
            self.assertEqual(depth_header["stamp_nsec"], 22)
            self.assertEqual(depth.shape, (96, 160))
            self.assertEqual(depth.dtype, np.dtype("<f4"))

            cloud_header, cloud = client.receive_cloud(10.0)
            self.assertEqual(cloud_header["type"], "cloud")
            self.assertEqual(cloud_header["pose_seq"], sequence)
            self.assertEqual(cloud_header["frame_id"], "world")
            self.assertEqual(cloud.shape[1], 4)
            self.assertEqual(cloud.dtype, np.dtype("<f4"))
            self.assertGreater(cloud.shape[0], 0)

    def test_timeout_without_pose(self):
        with Server(CONFIG_DEPTH) as server:
            client = self.client_for(server)
            with self.assertRaises(TimeoutError):
                client.receive_depth(0.3)

    def test_reconnect_after_server_restart(self):
        ports = (free_port(), free_port(), free_port())
        server = Server(CONFIG_DEPTH, ports=ports)
        server.start()
        client = self.client_for(server)
        client.send_pose([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], 1, 0)
        first_header, _ = client.receive_depth(10.0)
        self.assertEqual(first_header["pose_seq"], 1)
        server.stop()

        with self.assertRaises((TimeoutError, ConnectionError)):
            client.receive_depth(0.5)

        replacement = Server(CONFIG_DEPTH, ports=ports)
        replacement.start()
        try:
            sequence = client.send_pose([0.0, 0.0, 0.0],
                                        [0.0, 0.0, 0.0, 1.0], 2, 0)
            header, _ = client.receive_depth(10.0)
            self.assertEqual(header["pose_seq"], sequence)
            self.assertEqual(header["stamp_sec"], 2)
        finally:
            replacement.stop()

    def test_close_does_not_create_threads(self):
        with Server(CONFIG_BOTH) as server:
            before = threading.active_count()
            client = SensorClient(
                "127.0.0.1", server.pose_port,
                cloud_port=server.cloud_port, depth_port=server.depth_port)
            self.assertEqual(threading.active_count(), before)
            client.close()
            client.close()
            self.assertEqual(threading.active_count(), before)

    def test_receive_timeout_covers_configured_rates(self):
        self.assertGreaterEqual(receive_timeout_seconds(10.0, 30.0), 2.5)
        self.assertGreaterEqual(receive_timeout_seconds(1.0, 30.0), 3.0)
        self.assertGreaterEqual(receive_timeout_seconds(0.2, 30.0), 15.0)

    def test_import_without_rospy(self):
        env = dict(os.environ)
        env["PYTHONPATH"] = str(RUNTIME) + os.pathsep + env.get("PYTHONPATH", "")
        result = subprocess.run(
            [sys.executable, "-c",
             "import sensor_client, sys; assert 'rospy' not in sys.modules"],
            env=env, capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
