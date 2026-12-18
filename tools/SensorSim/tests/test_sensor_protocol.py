"""Version 2 sensor protocol tests shared with the C++ golden fixture."""

import copy
import json
import unittest
from pathlib import Path

import numpy as np

import sensor_protocol as sp
import tcp_protocol as legacy

DATA = Path(__file__).resolve().parent / "data"
GOLDEN_HEADER = DATA / "golden_depth_header_v2.json"


def golden_depth_payload():
    values = np.empty(160 * 96, dtype="<f4")
    for index in range(values.size):
        values[index] = np.float32(0.25 + (index % 1000) * 0.001)
    values[::97] = np.nan
    return values.tobytes()


def golden_header():
    return json.loads(GOLDEN_HEADER.read_text(encoding="utf-8"))


class DepthProtocolTest(unittest.TestCase):
    def test_golden_header_and_payload(self):
        header = golden_header()
        payload = golden_depth_payload()
        self.assertEqual(len(payload), 61440)
        sp.validate_depth_header(header, len(payload))
        depth = sp.decode_depth(header, payload)
        self.assertEqual(depth.shape, (96, 160))
        self.assertEqual(depth.dtype, np.dtype("<f4"))
        self.assertTrue(np.isnan(depth.reshape(-1)[0]))
        self.assertTrue(np.isnan(depth.reshape(-1)[97]))
        self.assertAlmostEqual(float(depth.reshape(-1)[1]), 0.251, places=6)

    def test_truncated_payload_rejected(self):
        header = golden_header()
        with self.assertRaises(ValueError):
            sp.validate_depth_header(header, 61396)
        with self.assertRaises(ValueError):
            sp.decode_depth(header, golden_depth_payload()[:-4])

    def test_wrong_version_rejected(self):
        header = golden_header()
        header["version"] = 1
        with self.assertRaises(ValueError):
            sp.validate_depth_header(header, 61440)

    def test_missing_required_fields_rejected(self):
        for key in ("depth_kind", "unit", "sensor_id", "encoding"):
            header = golden_header()
            del header[key]
            with self.assertRaises(ValueError, msg=key):
                sp.validate_depth_header(header, 61440)

    def test_bad_step_and_payload_bytes_rejected(self):
        header = golden_header()
        header["step"] = 632
        with self.assertRaises(ValueError):
            sp.validate_depth_header(header, 61440)
        header = golden_header()
        header["payload_bytes"] = 61396
        with self.assertRaises(ValueError):
            sp.validate_depth_header(header, 61440)

    def test_non_finite_intrinsics_rejected(self):
        header = golden_header()
        header["fx"] = float("inf")
        with self.assertRaises(ValueError):
            sp.validate_depth_header(header, 61440)

    def test_oversized_and_overflow_rejected(self):
        header = golden_header()
        header.update(width=5000, height=5000, step=20000, payload_bytes=100000000)
        with self.assertRaises(ValueError):
            sp.validate_depth_header(header, 100000000)
        header = golden_header()
        header.update(width=2000000000, height=2000000000,
                      step=8000000000, payload_bytes=8000000000)
        with self.assertRaises(ValueError):
            sp.validate_depth_header(header, 8000000000)


class PoseProtocolTest(unittest.TestCase):
    def test_pose_roundtrip_and_frame_validation(self):
        header = sp.encode_pose_header(
            seq=4, position=[1.0, 2.0, 3.0],
            orientation_xyzw=[0.0, 0.0, 0.0, 2.0],
            stamp_sec=5, stamp_nsec=6,
            world_frame="world", body_frame="base_link")
        sp.validate_pose_header(header, 0, world_frame="world",
                                body_frame="base_link")
        with self.assertRaises(ValueError):
            sp.validate_pose_header(header, 0, world_frame="odom",
                                    body_frame="base_link")
        with self.assertRaises(ValueError):
            sp.validate_pose_header(header, 0, world_frame="world",
                                    body_frame="odom")

    def test_version1_pose_rejected_by_v2(self):
        header = {
            "version": 1, "type": "pose", "seq": 1,
            "stamp_sec": 1, "stamp_nsec": 2,
            "position": [1.0, 2.0, 3.0],
            "orientation": [0.0, 0.0, 0.0, 1.0],
        }
        with self.assertRaises(ValueError):
            sp.validate_pose_header(header, 0)
        legacy.validate_pose_header(header, 0)


class CloudProtocolTest(unittest.TestCase):
    def cloud_header(self):
        return {
            "version": 2, "type": "cloud", "sensor_id": "lidar",
            "frame_seq": 3, "pose_seq": 2, "stamp_sec": 1, "stamp_nsec": 0,
            "frame_id": "world", "point_count": 2, "point_bytes": 32,
        }

    def test_cloud_v2(self):
        header = self.cloud_header()
        sp.validate_cloud_header(header, 32)
        payload = np.arange(8, dtype="<f4").tobytes()
        points = sp.decode_cloud(header, payload)
        self.assertEqual(points.shape, (2, 4))
        self.assertEqual(points.dtype, np.dtype("<f4"))
        with self.assertRaises(ValueError):
            sp.validate_cloud_header(header, 16)
        header["version"] = 1
        with self.assertRaises(ValueError):
            sp.validate_cloud_header(header, 32)

    def test_version1_cloud_still_validates_with_legacy(self):
        header = {
            "version": 1, "type": "cloud", "frame_seq": 1, "pose_seq": 1,
            "stamp_sec": 0, "stamp_nsec": 0, "frame_id": "world",
            "point_count": 1, "point_bytes": 16,
        }
        legacy.validate_cloud_header(header, 16)


if __name__ == "__main__":
    unittest.main()
