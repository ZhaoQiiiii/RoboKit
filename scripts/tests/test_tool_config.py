"""Tests for per-tool YAML overlay merging."""

import os
import tempfile
import unittest
from pathlib import Path

import yaml

from scripts.lib.config_loader import ConfigError
from scripts.lib.tool_config import (
    merge_tool_config,
    resolve_tool_config,
    write_tool_config,
)


class ToolConfigTests(unittest.TestCase):
    def setUp(self):
        self.tempdir = tempfile.TemporaryDirectory()
        self.addCleanup(self.tempdir.cleanup)
        self.dir = Path(self.tempdir.name)

    def write(self, name, text):
        path = self.dir / name
        path.write_text(text, encoding="utf-8")
        return path

    def test_tool_overlay_deep_merges(self):
        base = self.write("base.yaml", """
depth:
  far_m: 20
lidar:
  marsim:
    polar_resolution: 2.0
""")
        overlay = self.write("overlay.yaml", """
depth:
  far_m: 10
""")
        merged = merge_tool_config(base, [overlay])
        self.assertEqual(merged["depth"]["far_m"], 10)
        self.assertEqual(
            merged["lidar"]["marsim"]["polar_resolution"], 2.0)

    def test_tool_overlay_replaces_lists(self):
        base = self.write("base.yaml", """
streams:
  - topic: /a
  - topic: /b
""")
        overlay = self.write("overlay.yaml", """
streams:
  - topic: /c
""")
        merged = merge_tool_config(base, [overlay])
        self.assertEqual(merged["streams"], [{"topic": "/c"}])

    def test_write_tool_config_is_valid_yaml(self):
        config = {"mode": "depth", "depth": {"far_m": 10}}
        path = write_tool_config(config, self.dir / "out", "sensorsim")
        self.assertTrue(os.path.isabs(path))
        self.assertTrue(path.endswith("sensorsim.resolved.yaml"))
        self.assertEqual(
            yaml.safe_load(Path(path).read_text(encoding="utf-8")), config)

    def test_tool_overlay_rejects_relative_path(self):
        base = self.write("base.yaml", "mode: depth\n")
        overlay = self.write("overlay.yaml", "pcd: scene.pcd\n")
        with self.assertRaises(ConfigError) as raised:
            merge_tool_config(base, [overlay])
        self.assertIn("tool_config_relative_path", str(raised.exception))

    def test_resolve_without_overlays_returns_base(self):
        base = self.write("base.yaml", "mode: depth\n")
        resolved = resolve_tool_config(
            base, [], self.dir / "out", "sensorsim")
        self.assertEqual(resolved, os.path.abspath(str(base)))


if __name__ == "__main__":
    unittest.main()
