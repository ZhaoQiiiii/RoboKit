"""Tests for run-config schema validation and overlay loading."""

import copy
import os
import tempfile
import unittest
from pathlib import Path

from scripts.lib.config_loader import ConfigError
from scripts.lib.config_validate import load_run_config, validate_run_config


def minimal_config():
    return {
        "profile": "robokit",
        "run": {"tools": ["sensorsim"]},
        "sensorsim": {
            "pcd": "/tmp/a.pcd",
            "config": "/tmp/sensorsim.yaml",
        },
    }


class ValidateTests(unittest.TestCase):
    def setUp(self):
        self.tempdir = tempfile.TemporaryDirectory()
        self.addCleanup(self.tempdir.cleanup)
        self.dir = Path(self.tempdir.name)

    def write_yaml(self, text):
        handle = tempfile.NamedTemporaryFile(
            mode="w", suffix=".yaml", delete=False, encoding="utf-8")
        self.addCleanup(os.unlink, handle.name)
        with handle:
            handle.write(text)
        return handle.name

    def test_minimal_config_passes(self):
        validate_run_config(minimal_config())

    def test_legacy_flat_run_fields_pass(self):
        config = minimal_config()
        del config["run"]
        config["tools"] = ["sensorsim"]
        config["name"] = "robokit"
        validate_run_config(config)

    def test_both_run_layouts_rejected(self):
        config = minimal_config()
        config["tools"] = ["sensorsim"]
        with self.assertRaises(ConfigError) as raised:
            validate_run_config(config)
        self.assertIn("run_layout_conflict", str(raised.exception))

    def test_missing_identity_rejected(self):
        config = minimal_config()
        del config["profile"]
        with self.assertRaises(ConfigError) as raised:
            validate_run_config(config)
        message = str(raised.exception)
        self.assertIn("profile", message)
        self.assertIn("profile: robokit", message)

    def test_overlay_cannot_supply_missing_base_identity(self):
        base = self.write_yaml(
            "run: {tools: [sensorsim]}\n"
            "sensorsim: {pcd: /tmp/a.pcd, config: /tmp/sensorsim.yaml}\n")
        overlay = self.write_yaml("profile: robokit\n")
        with self.assertRaises(ConfigError) as raised:
            load_run_config(base, [overlay])
        self.assertIn("missing_config_identity", str(raised.exception))

    def test_missing_required_field_is_actionable(self):
        config = minimal_config()
        del config["run"]
        config["tools"] = ["gsplat"]
        config.pop("sensorsim")
        with self.assertRaises(ConfigError) as raised:
            validate_run_config(config)
        self.assertIn("gsplat.ply", str(raised.exception))

    def test_unknown_key_rejected(self):
        config = minimal_config()
        config["typo"] = 1
        with self.assertRaises(ConfigError) as raised:
            validate_run_config(config)
        self.assertIn("typo", str(raised.exception))

    def test_sensorsim_requires_pcd_and_params_or_config(self):
        config = minimal_config()
        del config["sensorsim"]["config"]
        with self.assertRaises(ConfigError):
            validate_run_config(config)

    def test_params_and_config_conflict_rejected(self):
        config = minimal_config()
        config["sensorsim"]["params"] = {"mode": "depth"}
        with self.assertRaises(ConfigError):
            validate_run_config(config)

    def test_invalid_backend_rejected(self):
        config = minimal_config()
        config["sensorsim"]["backend"] = "gpu"
        with self.assertRaises(ConfigError):
            validate_run_config(config)

    def test_port_range_and_auto(self):
        config = minimal_config()
        config["sensorsim"]["pose_port"] = 70000
        with self.assertRaises(ConfigError):
            validate_run_config(config)

        config = minimal_config()
        config["sensorsim"]["pose_port"] = "auto"
        validate_run_config(config)

    def test_extends_merges_and_overrides(self):
        base = self.write_yaml(
            "profile: robokit\n"
            "tools: [sensorsim]\n"
            "sensorsim: {pcd: /tmp/a.pcd, params: {mode: depth, "
            "depth: {far_m: 20}}}\n")
        variant = self.write_yaml(
            "extends: %s\n"
            "sensorsim: {params: {depth: {far_m: 10}}}\n" % base)
        config = load_run_config(variant)
        self.assertEqual(config["sensorsim"]["params"]["depth"]["far_m"], 10)
        self.assertEqual(config["sensorsim"]["params"]["mode"], "depth")

    def test_extends_cycle_rejected(self):
        first = self.dir / "first.yaml"
        second = self.dir / "second.yaml"
        first.write_text("extends: second.yaml\n", encoding="utf-8")
        second.write_text("extends: first.yaml\n", encoding="utf-8")
        with self.assertRaises(ConfigError) as raised:
            load_run_config(first)
        self.assertIn("config_extends_cycle", str(raised.exception))

    def test_extends_missing_parent_rejected(self):
        variant = self.write_yaml("extends: missing.yaml\n")
        with self.assertRaises(ConfigError) as raised:
            load_run_config(variant)
        self.assertIn("config_not_found", str(raised.exception))

    def test_extends_cannot_change_identity(self):
        base = self.write_yaml(
            "profile: robokit\n"
            "tools: [sensorsim]\n"
            "sensorsim: {pcd: /tmp/a.pcd, config: /tmp/sensorsim.yaml}\n")
        variant = self.write_yaml(
            "extends: %s\nprofile: other-profile\n" % base)
        with self.assertRaises(ConfigError) as raised:
            load_run_config(variant)
        self.assertIn("overlay_identity_mutation", str(raised.exception))

    def test_extends_paths_resolve_per_layer(self):
        base_dir = self.dir / "base"
        variant_dir = self.dir / "variant"
        base_dir.mkdir()
        variant_dir.mkdir()
        (base_dir / "sensorsim.yaml").write_text(
            "mode: depth\n", encoding="utf-8")
        (variant_dir / "sensorsim.yaml").write_text(
            "mode: lidar\n", encoding="utf-8")
        base = base_dir / "base.yaml"
        base.write_text(
            "profile: robokit\n"
            "tools: [sensorsim]\n"
            "sensorsim: {pcd: scene.pcd, config: sensorsim.yaml}\n",
            encoding="utf-8")
        variant = variant_dir / "variant.yaml"
        variant.write_text(
            "extends: %s\nsensorsim: {config: sensorsim.yaml}\n" % base,
            encoding="utf-8")
        config = load_run_config(variant)
        self.assertEqual(
            config["sensorsim"]["config"],
            str(variant_dir / "sensorsim.yaml"))
        self.assertEqual(
            config["sensorsim"]["pcd"], str(base_dir / "scene.pcd"))

    def test_overlay_cannot_change_identity(self):
        base = self.write_yaml(
            "profile: robokit\n"
            "run: {tools: [sensorsim]}\n"
            "sensorsim: {pcd: /tmp/a.pcd, config: /tmp/sensorsim.yaml}\n")
        overlay = self.write_yaml("profile: other-profile\n")
        with self.assertRaises(ConfigError) as raised:
            load_run_config(base, [overlay])
        self.assertIn("overlay_identity_mutation", str(raised.exception))

    def test_embedded_secret_rejected(self):
        config = minimal_config()
        config["gsplat"] = {"params": {"api_key": "x"}}
        with self.assertRaises(ConfigError):
            validate_run_config(config)

    def test_extra_env_secret_rejected(self):
        config = copy.deepcopy(minimal_config())
        config["container"] = {"extra_env": {"HF_TOKEN": "x"}}
        with self.assertRaises(ConfigError):
            validate_run_config(config)

    def test_container_runtime_fields_pass(self):
        config = minimal_config()
        config["container"] = {
            "image": "robokit:test",
            "gpus": "device=0,1",
            "network": "bridge",
            "ipc": "host",
            "user": "1000:1000",
            "mounts": [
                {"source": "/tmp/data", "target": "/data", "mode": "ro"},
            ],
            "extra_env": {"FOO": "bar"},
        }
        validate_run_config(config)

    def test_invalid_container_fields_rejected(self):
        invalid = {
            "gpus": "two",
            "network": 123,
            "mounts": [
                {"source": "relative/path", "target": "/data", "mode": "ro"},
            ],
            "extra_env": {"FOO": 1},
        }
        for field, value in invalid.items():
            with self.subTest(field=field):
                config = minimal_config()
                config["container"] = {field: value}
                with self.assertRaises(ConfigError):
                    validate_run_config(config)


if __name__ == "__main__":
    unittest.main()
