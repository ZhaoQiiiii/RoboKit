"""Baseline tests for the legacy OpenGL renderers.

`render_reference` captures the old GL behaviour as JSON.  These tests pin
the pixel / seam / range / ordering rules that the CPU and CUDA backends must
reproduce, and they fail when the reference tool is missing.

Run:
    xvfb-run -a env LIBGL_ALWAYS_SOFTWARE=1 \
        SENSOR_REFERENCE_BINARY="$PWD/build-reference/render_reference" \
        python3 -m unittest discover -s tests -p test_render_reference.py -v

Regenerate the golden sample:
    SENSOR_REFERENCE_BINARY=... python3 tests/test_render_reference.py --write-golden
"""

import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS_ROOT = Path(__file__).resolve().parent.parent
DATA = TOOLS_ROOT / "tests" / "data"
SCENES = DATA / "depth_scenes"
GOLDEN = DATA / "render_reference.json"
BINARY = Path(os.environ.get(
    "SENSOR_REFERENCE_BINARY", str(TOOLS_ROOT / "build-reference" / "render_reference")))

DEPTH_CONFIG = DATA / "sensor_depth_rules.yaml"
FULL_PATTERN_CONFIG = DATA / "lidar_full_2deg.yaml"
INF_PATTERN_CONFIG = DATA / "lidar_full_10deg_inf.yaml"
MID360_CONFIG = DATA / "lidar_mid360_2deg.yaml"

DEPTH_CASES = (
    "pixel_center.pcd",
    "pixel_boundary.pcd",
    "pixel_boundary_x.pcd",
    "clip_near_exact.pcd",
    "clip_near_inside.pcd",
    "clip_near_outside.pcd",
    "clip_far_exact.pcd",
    "clip_far_inside.pcd",
    "clip_far_quantized.pcd",
    "clip_far_outside.pcd",
)
LIDAR_CASES = ("lidar_seam.pcd", "lidar_equal_range.pcd")
PATTERN_TIMES = (0.0, 0.1, 0.2)

# Default depth camera: 160x96, fx=fy=80, cx=79.5, cy=47.5, near=0.1, far=20.
DEPTH_INDEX = {"width": 160, "height": 96}


def require_binary(testcase):
    if not BINARY.is_file():
        raise AssertionError(
            "缺少 reference binary: %s（先构建 SensorSim 并生成场景）" % BINARY)


def run_reference(sensor, scene, config, pattern_times=(0.0,)):
    with tempfile.NamedTemporaryFile(suffix=".json") as output:
        command = [
            str(BINARY),
            "--sensor", sensor,
            "--scene", str(scene),
            "--config", str(config),
            "--output", output.name,
        ]
        for pattern_time in pattern_times:
            command.extend(["--pattern-time", repr(pattern_time)])
        result = subprocess.run(command, capture_output=True, text=True,
                                timeout=300)
        if result.returncode != 0:
            raise AssertionError(
                "render_reference 失败 (%d):\n%s\n%s"
                % (result.returncode, result.stdout, result.stderr))
        return json.loads(Path(output.name).read_text(encoding="utf-8"))


def rounded(values, digits=6):
    return [round(value, digits) for value in values]


def depth_case(name, report):
    return {
        "config": DEPTH_CONFIG.name,
        "width": report["width"],
        "height": report["height"],
        "mask": report["mask"],
        "values": rounded(report["values"]),
    }


def lidar_case(name, report):
    return {
        "config": name,
        "frames": [
            {
                "pattern_time": frame["pattern_time"],
                "point_count": frame["point_count"],
                "points": rounded(
                    [component for point in frame.get("points", [])
                     for component in point]),
                "first_points": rounded(
                    [component for point in frame.get("first_points", [])
                     for component in point]),
                "last_points": rounded(
                    [component for point in frame.get("last_points", [])
                     for component in point]),
            }
            for frame in report["frames"]
        ],
    }


def collect_reference():
    require_binary(None)
    cases = {"depth": {}, "lidar": {}, "pattern_sequence": {}}
    for scene in DEPTH_CASES:
        report = run_reference("depth", SCENES / scene, DEPTH_CONFIG)
        cases["depth"][scene] = depth_case(scene, report)
    for scene in LIDAR_CASES:
        report = run_reference("lidar", SCENES / scene, FULL_PATTERN_CONFIG)
        cases["lidar"][scene] = lidar_case(FULL_PATTERN_CONFIG.name, report)
    report = run_reference("lidar", SCENES / "lidar_pattern_grid.pcd",
                           MID360_CONFIG, PATTERN_TIMES)
    cases["pattern_sequence"] = {
        "config": MID360_CONFIG.name,
        "scene": "lidar_pattern_grid.pcd",
        "times": list(PATTERN_TIMES),
        "frames": [
            {
                "pattern_time": frame["pattern_time"],
                "point_count": frame["point_count"],
                "point_fingerprint": frame["point_fingerprint"],
                "pattern_cells": frame["pattern_cells"],
                "pattern_mask_fingerprint": frame["pattern_mask_fingerprint"],
                "first_points": rounded(
                    [component for point in frame.get("first_points", [])
                     for component in point]),
                "last_points": rounded(
                    [component for point in frame.get("last_points", [])
                     for component in point]),
            }
            for frame in report["frames"]
        ],
    }
    cases["rules_source"] = {
        "depth": "render_reference.cpp depth rules",
        "lidar": "render_reference.cpp lidar rules",
    }
    return cases


class RenderReferenceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        require_binary(cls)

    def test_depth_pixel_centers_and_clip_boundaries(self):
        report = run_reference("depth", SCENES / "pixel_center.pcd",
                               DEPTH_CONFIG)
        self.assertEqual(report["width"], DEPTH_INDEX["width"])
        self.assertEqual(report["height"], DEPTH_INDEX["height"])
        center = 47 * DEPTH_INDEX["width"] + 79
        self.assertEqual(report["mask"], [center])
        self.assertAlmostEqual(report["values"][0], 5.0, places=4)

        # Exactly on a vertical pixel boundary: llvmpipe keeps the lower
        # column.
        report = run_reference("depth", SCENES / "pixel_boundary_x.pcd",
                               DEPTH_CONFIG)
        self.assertEqual(report["mask"], [47 * DEPTH_INDEX["width"] + 79])
        self.assertAlmostEqual(report["values"][0], 5.0, places=4)

        # Exactly on a pixel corner: llvmpipe drops the point entirely.
        report = run_reference("depth", SCENES / "pixel_boundary.pcd",
                               DEPTH_CONFIG)
        self.assertEqual(report["mask"], [])

        expectations = {
            "clip_near_exact.pcd": True,
            "clip_near_inside.pcd": True,
            "clip_near_outside.pcd": False,
            # GL_LESS against the cleared 1.0 depth buffer drops z==far, and
            # 1 um inside far is below the D24 quantum.
            "clip_far_exact.pcd": False,
            "clip_far_inside.pcd": True,
            "clip_far_quantized.pcd": False,
            "clip_far_outside.pcd": False,
        }
        for scene, visible in expectations.items():
            report = run_reference("depth", SCENES / scene, DEPTH_CONFIG)
            self.assertEqual(bool(report["mask"]), visible, scene)
            if visible:
                self.assertEqual(report["mask"],
                                 [47 * DEPTH_INDEX["width"] + 79], scene)

    def test_lidar_seam_and_equal_ranges(self):
        report = run_reference("lidar", SCENES / "lidar_seam.pcd",
                               FULL_PATTERN_CONFIG)
        frame = report["frames"][0]
        self.assertGreater(frame["point_count"], 0)
        points = frame["points"]
        self.assertLessEqual(len(points), 256)
        azimuths = []
        ranges = []
        for x, y, z, _intensity in points:
            azimuths.append(math.degrees(math.atan2(y, x)))
            ranges.append(math.sqrt(x * x + y * y + z * z))
        self.assertTrue(any(abs(value) > 179.5 for value in azimuths),
                        "seam columns missing: %r" % azimuths)
        for value in ranges:
            self.assertAlmostEqual(value, 5.0, delta=0.02)
        # v/u order: top-down rows, u ascending.
        width = 180
        height = 53
        previous = (-1, -1)
        for x, y, z, _intensity in points:
            azimuth = -math.atan2(y, x) / math.pi
            u = int(math.floor((azimuth + 1.0) * 0.5 * width))
            elevation = math.atan2(z, math.hypot(x, y))
            # The shader scales elevation by 360 / vertical_fov (105°).
            window_v = ((elevation / math.pi) * (360.0 / 105.0) + 1.0) * 0.5 * height
            row = height - 1 - int(math.floor(window_v))
            u = min(max(u, 0), width - 1)
            row = min(max(row, 0), height - 1)
            self.assertGreaterEqual((row, u), previous,
                                    "point order is not row-major")
            previous = (row, u)

        report = run_reference("lidar", SCENES / "lidar_equal_range.pcd",
                               FULL_PATTERN_CONFIG)
        points = report["frames"][0]["points"]
        self.assertGreater(len(points), 0)
        for x, y, z, _intensity in points:
            self.assertAlmostEqual(math.sqrt(x * x + y * y + z * z), 4.9,
                                   delta=0.02)
            self.assertAlmostEqual(_intensity, 0.0, places=6)

    def test_lidar_pattern_sequence(self):
        first = run_reference("lidar", SCENES / "lidar_pattern_grid.pcd",
                              MID360_CONFIG, PATTERN_TIMES)
        second = run_reference("lidar", SCENES / "lidar_pattern_grid.pcd",
                               MID360_CONFIG, PATTERN_TIMES)
        self.assertEqual(
            [frame["point_count"] for frame in first["frames"]],
            [frame["point_count"] for frame in second["frames"]])
        counts = [frame["point_count"] for frame in first["frames"]]
        self.assertTrue(all(count > 0 for count in counts), counts)
        self.assertEqual(len(set(first["frames"][index]["point_fingerprint"]
                                 for index in range(len(counts)))), len(counts),
                         "pattern_time did not change the MID_360 pattern")

    def test_lidar_range_boundaries(self):
        report = run_reference("lidar", SCENES / "lidar_range_boundary.pcd",
                               INF_PATTERN_CONFIG)
        points = report["frames"][0]["points"]
        self.assertGreater(len(points), 0)
        # The 0.1001 m point is a real observation; blind-exact (0.1) and
        # everything at/after horizon-0.1 become 2*horizon inf points.
        real = [point for point in points
                if math.sqrt(point[0] ** 2 + point[1] ** 2 + point[2] ** 2) < 1.0]
        self.assertEqual(len(real), 1, real)
        self.assertAlmostEqual(
            math.sqrt(real[0][0] ** 2 + real[0][1] ** 2 + real[0][2] ** 2),
            0.1001, delta=0.01)
        inf = [point for point in points
               if math.sqrt(point[0] ** 2 + point[1] ** 2 + point[2] ** 2) > 15.0]
        self.assertTrue(inf, "inf points missing")
        for point in inf:
            self.assertAlmostEqual(
                math.sqrt(point[0] ** 2 + point[1] ** 2 + point[2] ** 2),
                20.0, delta=0.02)

    def test_reference_matches_golden(self):
        self.assertTrue(GOLDEN.is_file(),
                        "缺少 %s（可用 --write-golden 生成）" % GOLDEN)
        golden = json.loads(GOLDEN.read_text(encoding="utf-8"))
        live = collect_reference()
        self.assertEqual(sorted(live["depth"]), sorted(golden["depth"]))
        for scene in golden["depth"]:
            expected = golden["depth"][scene]
            actual = live["depth"][scene]
            self.assertEqual(actual["mask"], expected["mask"], scene)
            self.assertEqual(len(actual["values"]), len(expected["values"]),
                             scene)
            for got, want in zip(actual["values"], expected["values"]):
                self.assertAlmostEqual(got, want, delta=1e-3, msg=scene)
        for scene in golden["lidar"]:
            expected = golden["lidar"][scene]
            actual = live["lidar"][scene]
            self.assertEqual(actual["frames"][0]["point_count"],
                             expected["frames"][0]["point_count"], scene)
            for got, want in zip(actual["frames"][0]["points"],
                                 expected["frames"][0]["points"]):
                self.assertAlmostEqual(got, want, delta=1e-3, msg=scene)
        expected = golden["pattern_sequence"]
        actual = live["pattern_sequence"]
        self.assertEqual([frame["point_count"] for frame in actual["frames"]],
                         [frame["point_count"] for frame in expected["frames"]])
        for got, want in zip(actual["frames"], expected["frames"]):
            for got_point, want_point in zip(got["first_points"],
                                             want["first_points"]):
                self.assertAlmostEqual(got_point, want_point, delta=1e-3)
            for got_point, want_point in zip(got["last_points"],
                                             want["last_points"]):
                self.assertAlmostEqual(got_point, want_point, delta=1e-3)


if __name__ == "__main__":
    if "--write-golden" in sys.argv:
        GOLDEN.write_text(
            json.dumps(collect_reference(), indent=2, sort_keys=True) + "\n",
            encoding="utf-8")
        print("wrote %s" % GOLDEN)
        raise SystemExit(0)
    unittest.main()
