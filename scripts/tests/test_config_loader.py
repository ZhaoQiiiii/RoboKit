"""Tests for config_loader."""

import os
import tempfile
import unittest

from scripts.lib.config_loader import (
    ConfigError,
    deep_merge,
    merge_configs,
    read_config,
)


class ConfigLoaderTests(unittest.TestCase):
    def write_yaml(self, text, suffix=".yaml"):
        handle = tempfile.NamedTemporaryFile(
            mode="w", suffix=suffix, delete=False, encoding="utf-8")
        self.addCleanup(os.unlink, handle.name)
        with handle:
            handle.write(text)
        return handle.name

    def test_read_config_rejects_duplicate_keys(self):
        path = self.write_yaml(
            "run: {tools: [gsplat], tools: [sensorsim]}\n")
        with self.assertRaises(ConfigError) as raised:
            read_config(path)
        self.assertIn("duplicate_config_key", str(raised.exception))

    def test_read_config_rejects_non_mapping_root(self):
        path = self.write_yaml("- a\n- b\n")
        with self.assertRaises(ConfigError) as raised:
            read_config(path)
        self.assertIn("config_root_must_be_mapping", str(raised.exception))

    def test_read_config_rejects_invalid_yaml(self):
        path = self.write_yaml("run: [unclosed\n")
        with self.assertRaises(ConfigError) as raised:
            read_config(path)
        self.assertIn("invalid_config_yaml", str(raised.exception))

    def test_read_config_rejects_missing_file(self):
        with self.assertRaises(ConfigError) as raised:
            read_config("/nonexistent/robokit-config.yaml")
        self.assertIn("config_not_found", str(raised.exception))

    def test_read_config_rejects_non_yaml_extension(self):
        path = self.write_yaml("run: {}\n", suffix=".json")
        with self.assertRaises(ConfigError) as raised:
            read_config(path)
        self.assertIn("config_must_be_yaml", str(raised.exception))

    def test_deep_merge_maps_and_replaces_lists(self):
        base = {"run": {"tools": ["gsplat"], "name": "a"}}
        override = {"run": {"tools": ["sensorsim"]}}
        merged = deep_merge(base, override)
        self.assertEqual(
            merged["run"], {"tools": ["sensorsim"], "name": "a"})
        self.assertEqual(
            base["run"], {"tools": ["gsplat"], "name": "a"})

    def test_merge_configs_applies_overlays_in_order(self):
        base = {"run": {"name": "base"}}
        first = {"run": {"name": "first", "detach": True}}
        second = {"run": {"name": "second"}}
        merged = merge_configs(base, [first, second])
        self.assertEqual(merged["run"], {"name": "second", "detach": True})


if __name__ == "__main__":
    unittest.main()
