"""Tests for the shared PCD/PLY scene reader."""

import tempfile
import unittest
from pathlib import Path

import numpy as np

from ply_to_pcd import PlyFormatError, write_binary_pcd
from scene_reader import detect_scene_format, load_scene_xyz_i


def write_ascii_ply(path, rows, fields=("x", "y", "z", "intensity")):
    header = ["ply", "format ascii 1.0", "element vertex %d" % len(rows)]
    header.extend("property float %s" % name for name in fields)
    header.append("end_header")
    body = [" ".join(str(value) for value in row) for row in rows]
    path.write_text("\n".join(header + body) + "\n", encoding="ascii")


class SceneReaderTest(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp_dir.cleanup)
        self.root = Path(self.temp_dir.name)

    def test_loads_pcd(self):
        path = self.root / "scene.pcd"
        write_binary_pcd(path, np.array([[1, 2, 3, 4], [5, 6, 7, 8]],
                                        dtype="<f4"))
        points = load_scene_xyz_i(str(path))
        np.testing.assert_allclose(points, [[1, 2, 3, 4], [5, 6, 7, 8]])

    def test_loads_ply_with_intensity(self):
        path = self.root / "scene.ply"
        write_ascii_ply(path, [(1, 2, 3, 4), (5, 6, 7, 8)])
        points = load_scene_xyz_i(str(path))
        np.testing.assert_allclose(points, [[1, 2, 3, 4], [5, 6, 7, 8]])

    def test_missing_intensity_defaults_to_zero(self):
        path = self.root / "scene.ply"
        write_ascii_ply(path, [(1, 2, 3)], fields=("x", "y", "z"))
        points = load_scene_xyz_i(str(path))
        np.testing.assert_allclose(points, [[1, 2, 3, 0]])

    def test_extensionless_ply_is_detected_by_magic(self):
        path = self.root / "scene"
        write_ascii_ply(path, [(1, 2, 3)], fields=("x", "y", "z"))
        self.assertEqual(detect_scene_format(str(path)), "ply")

    def test_ply_content_with_pcd_extension_is_detected_by_magic(self):
        path = self.root / "scene.pcd"
        write_ascii_ply(path, [(1, 2, 3)], fields=("x", "y", "z"))
        points = load_scene_xyz_i(str(path))
        np.testing.assert_allclose(points, [[1, 2, 3, 0]])

    def test_unsupported_format_raises(self):
        path = self.root / "scene.txt"
        path.write_text("not a point cloud\n", encoding="ascii")
        with self.assertRaises(ValueError):
            load_scene_xyz_i(str(path))

    def test_missing_file_raises_oserror(self):
        with self.assertRaises(OSError):
            load_scene_xyz_i(str(self.root / "missing.pcd"))

    def test_gaussian_ply_is_rejected(self):
        path = self.root / "gaussian.ply"
        write_ascii_ply(
            path,
            [(1, 2, 3, 0.1, 0.9, 0.01, 1.0)],
            fields=("x", "y", "z", "f_dc_0", "opacity", "scale_0", "rot_0"),
        )
        with self.assertRaises(PlyFormatError):
            load_scene_xyz_i(str(path))


if __name__ == "__main__":
    unittest.main()
