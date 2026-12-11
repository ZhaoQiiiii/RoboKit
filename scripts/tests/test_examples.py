"""Tests for the shipped base and extends example configs."""

import unittest
from pathlib import Path

from scripts.lib.config_validate import load_run_config

REPO_ROOT = Path(__file__).resolve().parents[2]
BASE_EXAMPLE = REPO_ROOT / "configs/base.yaml"
EXTENDS_EXAMPLE = REPO_ROOT / "configs/example.yaml"


class ExampleTests(unittest.TestCase):
    def test_base_example_validates(self):
        load_run_config(BASE_EXAMPLE)

    def test_extends_example_validates(self):
        load_run_config(EXTENDS_EXAMPLE)

    def test_extends_example_changes_expected_fields(self):
        config = load_run_config(EXTENDS_EXAMPLE)
        self.assertEqual(config["sensorsim"]["backend"], "cuda")
        self.assertEqual(config["sensorsim"]["pose_port"], 19100)
        self.assertEqual(
            config["sensorsim"]["params"]["depth"]["far_m"], 30)
        self.assertEqual(config["tools"], ["gsplat", "lidar", "rerun"])


if __name__ == "__main__":
    unittest.main()
