"""ROS message builder tests (requires ROS 1 sensor_msgs)."""

import json
import unittest
from pathlib import Path

import numpy as np
import rospy

from cloud2 import cloud2_from_xyz_i
from sensor_messages import camera_info_message, depth_message

DATA = Path(__file__).resolve().parent / "data"
GOLDEN_HEADER = DATA / "golden_depth_header_v2.json"


class SensorMessagesTest(unittest.TestCase):
    def setUp(self):
        self.header = json.loads(GOLDEN_HEADER.read_text(encoding="utf-8"))
        self.depth = np.full((96, 160), 5.0, dtype=np.float32)
        self.depth[0, 0] = np.nan
        self.depth[0, 1] = 3.5

    def test_depth_image_is_32fc1_with_nan(self):
        message = depth_message(self.header, self.depth)
        self.assertEqual(message.encoding, "32FC1")
        self.assertEqual(message.step, 640)
        self.assertEqual(message.height, 96)
        self.assertEqual(message.width, 160)
        self.assertEqual(message.is_bigendian, 0)
        self.assertEqual(message.header.frame_id, "depth_optical")
        self.assertEqual(message.header.stamp.secs, 5)
        self.assertEqual(message.header.stamp.nsecs, 4)
        self.assertEqual(len(message.data), 61440)

        values = np.frombuffer(message.data, dtype="<f4")
        self.assertTrue(np.isnan(values[0]))
        self.assertAlmostEqual(float(values[1]), 3.5, places=6)

    def test_camera_info_matches_header(self):
        image = depth_message(self.header, self.depth)
        info = camera_info_message(self.header)
        self.assertEqual(info.header.frame_id, image.header.frame_id)
        self.assertEqual(info.header.stamp.secs, image.header.stamp.secs)
        self.assertEqual(info.header.stamp.nsecs, image.header.stamp.nsecs)
        self.assertEqual(info.height, 96)
        self.assertEqual(info.width, 160)
        self.assertEqual(list(info.K), [80.0, 0.0, 79.5,
                                        0.0, 80.0, 47.5,
                                        0.0, 0.0, 1.0])
        self.assertEqual(list(info.R), [1.0, 0.0, 0.0,
                                        0.0, 1.0, 0.0,
                                        0.0, 0.0, 1.0])
        self.assertEqual(list(info.P), [80.0, 0.0, 79.5, 0.0,
                                        0.0, 80.0, 47.5, 0.0,
                                        0.0, 0.0, 1.0, 0.0])
        self.assertEqual(list(info.D), [])

    def test_cloud_uses_world_frame_and_xyzi(self):
        points = np.array([[1.0, 2.0, 3.0, 4.0]], dtype="<f4")
        message = cloud2_from_xyz_i(points, rospy.Time(7, 8), "world")
        self.assertEqual(message.header.frame_id, "world")
        self.assertEqual(message.header.stamp.secs, 7)
        self.assertEqual(message.header.stamp.nsecs, 8)
        self.assertEqual(message.point_step, 16)
        self.assertEqual(message.width, 1)
        self.assertFalse(message.is_bigendian)
        self.assertEqual(len(message.data), 16)


if __name__ == "__main__":
    unittest.main()
