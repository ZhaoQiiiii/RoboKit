"""ROS 1 integration: fake odom + real sensor_sim_tcp + sensor_ros_bridge."""

import math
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
import rospy
import tf2_ros
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

from test_sensor_server import Server

ROOT = Path(__file__).resolve().parent.parent
RUNTIME = ROOT / "runtime"
BRIDGE = RUNTIME / "sensor_ros_bridge.py"
CONFIG = ROOT / "tests" / "data" / "sensors" / "ros_bridge.yaml"
SCENE = ROOT / "tests" / "data" / "depth_scenes" / "server_wall.pcd"
ROS_PORT = 11399
EXPECTED_TRANSLATION = (0.2, -0.1, 0.05)
EXPECTED_ROTATION_XYZW = (-0.5, 0.5, -0.5, 0.5)


def port_open(port):
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.2):
            return True
    except OSError:
        return False


def wait_until(predicate, timeout=30.0, interval=0.05):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return False


class RosBridgeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not SCENE.is_file():
            subprocess.run(
                [sys.executable, str(ROOT / "tests" / "make_depth_scene.py")],
                check=True)

        cls.xvfb = subprocess.Popen(
            ["Xvfb", ":98", "-screen", "0", "1280x1024x24", "-ac"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.0)
        os.environ["DISPLAY"] = ":98"
        os.environ["LIBGL_ALWAYS_SOFTWARE"] = "1"

        cls.roscore = None
        if not port_open(ROS_PORT):
            env = dict(os.environ)
            env["ROS_MASTER_URI"] = "http://127.0.0.1:%d" % ROS_PORT
            env["ROS_HOME"] = "/tmp/ros_home_sensorsim_test"
            os.makedirs(env["ROS_HOME"], exist_ok=True)
            cls.roscore = subprocess.Popen(
                ["roscore", "-p", str(ROS_PORT)],
                env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                start_new_session=True)
        if not wait_until(lambda: port_open(ROS_PORT), timeout=30.0):
            raise AssertionError("roscore 未启动")
        os.environ["ROS_MASTER_URI"] = "http://127.0.0.1:%d" % ROS_PORT

        rospy.init_node("sensor_bridge_test", anonymous=True,
                        disable_signals=True)
        cls.messages_lock = threading.Lock()
        cls.images = []
        cls.infos = []
        cls.clouds = []
        cls.global_clouds = []
        cls.subscribers = [
            rospy.Subscriber("/sensor_sim/depth/image_raw", Image,
                             cls._image_callback, queue_size=10),
            rospy.Subscriber("/sensor_sim/depth/camera_info", CameraInfo,
                             cls._info_callback, queue_size=10),
            rospy.Subscriber("/super/sim/cloud_registered", PointCloud2,
                             cls._cloud_callback, queue_size=10),
            rospy.Subscriber("/super/sim/global_pc", PointCloud2,
                             cls._global_callback, queue_size=10),
        ]
        cls.tf_buffer = tf2_ros.Buffer()
        cls.tf_listener = tf2_ros.TransformListener(cls.tf_buffer)

        cls.odom_publisher = rospy.Publisher(
            "/super/sim/lidar_slam/odom", Odometry, queue_size=10)
        cls.odom_stop = threading.Event()
        cls.odom_thread = threading.Thread(
            target=cls._publish_odom, name="fake-odom", daemon=True)
        cls.odom_thread.start()

        cls.server = Server(CONFIG, scene=SCENE).start()
        env = dict(os.environ)
        env["PYTHONPATH"] = str(RUNTIME) + os.pathsep + env.get("PYTHONPATH", "")
        cls.bridge = subprocess.Popen(
            [
                sys.executable, "-u", str(BRIDGE),
                "--config_file", str(CONFIG),
                "--host", "127.0.0.1",
                "--pose-port", str(cls.server.pose_port),
                "--cloud-port", str(cls.server.cloud_port),
                "--depth-port", str(cls.server.depth_port),
                "--pcd-file", str(SCENE),
            ],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True)
        cls.bridge_output = []
        cls.bridge_reader = threading.Thread(
            target=cls._read_bridge_output, daemon=True)
        cls.bridge_reader.start()
        if not wait_until(lambda: "SensorSim bridge started" in cls.bridge_text(),
                          timeout=30.0):
            raise AssertionError("bridge 未启动:\n" + cls.bridge_text())

    @classmethod
    def _publish_odom(cls):
        while not cls.odom_stop.is_set():
            message = Odometry()
            message.header.stamp = rospy.Time.now()
            message.header.frame_id = "world"
            message.child_frame_id = "base_link"
            message.pose.pose.orientation.w = 1.0
            cls.odom_publisher.publish(message)
            time.sleep(0.05)

    @classmethod
    def _image_callback(cls, message):
        with cls.messages_lock:
            cls.images.append(message)
            del cls.images[:-200]

    @classmethod
    def _info_callback(cls, message):
        with cls.messages_lock:
            cls.infos.append(message)
            del cls.infos[:-200]

    @classmethod
    def _cloud_callback(cls, message):
        with cls.messages_lock:
            cls.clouds.append(message)
            del cls.clouds[:-100]

    @classmethod
    def _global_callback(cls, message):
        with cls.messages_lock:
            cls.global_clouds.append(message)
            del cls.global_clouds[:-10]

    @classmethod
    def _read_bridge_output(cls):
        for line in cls.bridge.stdout:
            with cls.messages_lock:
                cls.bridge_output.append(line)
                del cls.bridge_output[:-400]

    @classmethod
    def bridge_text(cls):
        with cls.messages_lock:
            return "".join(cls.bridge_output)

    def test_cloud_topics(self):
        self.assertTrue(wait_until(lambda: len(self.clouds) > 0, 30.0))
        with self.messages_lock:
            cloud = self.clouds[-1]
        self.assertEqual(cloud.header.frame_id, "world")
        self.assertEqual(cloud.point_step, 16)
        self.assertGreater(cloud.width, 0)
        self.assertEqual(len(cloud.data), cloud.width * 16)

        self.assertTrue(wait_until(lambda: len(self.global_clouds) > 0, 30.0))
        with self.messages_lock:
            global_cloud = self.global_clouds[-1]
        self.assertEqual(global_cloud.header.frame_id, "world")
        self.assertGreater(global_cloud.width, 0)

    def test_image_and_camera_info(self):
        self.assertTrue(wait_until(
            lambda: len(self.images) > 0 and len(self.infos) > 0, 30.0))
        with self.messages_lock:
            images = list(self.images)
            infos = list(self.infos)
        info_stamps = {(item.header.stamp.secs, item.header.stamp.nsecs)
                       for item in infos}
        matching = [image for image in images
                    if (image.header.stamp.secs,
                        image.header.stamp.nsecs) in info_stamps]
        self.assertTrue(matching, "没有 stamp 相同的 Image/CameraInfo 对")
        image = matching[-1]
        info = next(item for item in infos
                    if item.header.stamp.secs == image.header.stamp.secs
                    and item.header.stamp.nsecs == image.header.stamp.nsecs)
        self.assertEqual(image.encoding, "32FC1")
        self.assertEqual(image.step, 640)
        self.assertEqual(image.is_bigendian, 0)
        self.assertEqual(image.header.frame_id, "depth_optical")
        self.assertEqual(len(image.data), 61440)
        self.assertEqual(info.header.frame_id, image.header.frame_id)
        self.assertEqual(info.width, 160)
        self.assertEqual(info.height, 96)
        self.assertEqual(list(info.K), [80.0, 0.0, 79.5,
                                        0.0, 80.0, 47.5,
                                        0.0, 0.0, 1.0])
        values = np.frombuffer(image.data, dtype="<f4")
        self.assertGreater(int(np.isfinite(values).sum()), 0)

    def test_static_transform(self):
        transform = None
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            try:
                transform = self.tf_buffer.lookup_transform(
                    "base_link", "depth_optical", rospy.Time(0),
                    rospy.Duration(1.0))
                break
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException):
                time.sleep(0.1)
        self.assertIsNotNone(transform, "缺少 base_link -> depth_optical 静态 TF")
        translation = transform.transform.translation
        self.assertAlmostEqual(translation.x, EXPECTED_TRANSLATION[0], places=6)
        self.assertAlmostEqual(translation.y, EXPECTED_TRANSLATION[1], places=6)
        self.assertAlmostEqual(translation.z, EXPECTED_TRANSLATION[2], places=6)
        rotation = transform.transform.rotation
        actual = np.array([rotation.x, rotation.y, rotation.z, rotation.w])
        expected = np.array(EXPECTED_ROTATION_XYZW)
        self.assertGreater(abs(float(np.dot(actual, expected))), 0.999)

    def test_rates_differ(self):
        with self.messages_lock:
            self.images.clear()
            self.clouds.clear()
        time.sleep(3.0)
        with self.messages_lock:
            image_count = len(self.images)
            cloud_count = len(self.clouds)
        self.assertGreater(image_count, 5)
        self.assertGreater(cloud_count, 1)
        self.assertGreater(image_count, cloud_count)

    def test_frame_mismatch_rejected(self):
        for _ in range(10):
            message = Odometry()
            message.header.stamp = rospy.Time.now()
            message.header.frame_id = "world"
            message.child_frame_id = "wrong_body"
            message.pose.pose.orientation.w = 1.0
            self.odom_publisher.publish(message)
            time.sleep(0.05)
        self.assertTrue(wait_until(
            lambda: "child_frame_id" in self.bridge_text(), 10.0))

    def test_reconnect_after_server_restart(self):
        ports = (self.server.pose_port, self.server.cloud_port,
                 self.server.depth_port)
        with self.messages_lock:
            self.images.clear()
            self.clouds.clear()
        self.server.stop()
        replacement = Server(CONFIG, scene=SCENE, ports=ports).start()
        self.__class__.server = replacement
        self.assertTrue(wait_until(lambda: len(self.images) > 0, 30.0),
                        "服务重启后 bridge 未恢复图像")
        self.assertTrue(wait_until(lambda: len(self.clouds) > 0, 30.0),
                        "服务重启后 bridge 未恢复点云")

    def test_z_stop_cleanup(self):
        status = self._stop_bridge()
        self.assertIn(status, (0, -signal.SIGTERM))

    @classmethod
    def _stop_bridge(cls):
        if cls.bridge is None:
            return 0
        if cls.bridge.poll() is None:
            cls.bridge.send_signal(signal.SIGTERM)
            try:
                cls.bridge.wait(timeout=10)
            except subprocess.TimeoutExpired:
                cls.bridge.kill()
                cls.bridge.wait(timeout=5)
        if cls.bridge_reader.is_alive():
            cls.bridge_reader.join(timeout=2)
        if cls.bridge.stdout is not None:
            cls.bridge.stdout.close()
        return cls.bridge.returncode

    @classmethod
    def tearDownClass(cls):
        try:
            cls._stop_bridge()
        except Exception:
            pass
        if getattr(cls, "server", None) is not None:
            cls.server.stop()
        if getattr(cls, "odom_stop", None) is not None:
            cls.odom_stop.set()
        if getattr(cls, "odom_thread", None) is not None:
            cls.odom_thread.join(timeout=2)
        for subscriber in getattr(cls, "subscribers", []):
            subscriber.unregister()
        try:
            rospy.signal_shutdown("test done")
        except Exception:
            pass
        if getattr(cls, "roscore", None) is not None:
            try:
                os.killpg(os.getpgid(cls.roscore.pid), signal.SIGTERM)
                cls.roscore.wait(timeout=5)
            except Exception:
                pass
        if getattr(cls, "xvfb", None) is not None:
            cls.xvfb.terminate()
            try:
                cls.xvfb.wait(timeout=5)
            except subprocess.TimeoutExpired:
                cls.xvfb.kill()


if __name__ == "__main__":
    unittest.main()
