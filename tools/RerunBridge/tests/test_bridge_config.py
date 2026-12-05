import tempfile
import unittest
from pathlib import Path

from bridge_config import load_config, normalize_config, write_config_json


class NewSchemaTest(unittest.TestCase):
    def test_defaults_and_entity_resolution(self):
        config = normalize_config({
            "version": 1,
            "rerun": {"entity_prefix": "/world/drone"},
            "streams": [
                {"topic": "/camera/color", "type": "compressed_image", "hz": 12},
                {"topic": "/lidar", "type": "point_cloud2"},
                {"topic": "/odom", "type": "odometry", "robot_body": True},
                {"topic": "/path", "type": "path"},
                {"topic": "/info", "type": "camera_info"},
                {"topic": "/depth", "type": "depth"},
                {"topic": "/markers", "type": "marker"},
                {"topic": "/markers_array", "type": "marker_array"},
            ],
        })
        self.assertEqual(config["rerun"]["app"], "rerun-bridge")
        self.assertEqual(config["rerun"]["url"], "rerun+http://127.0.0.1:9876/proxy")
        self.assertEqual(config["rerun"]["world_root"], "/world")
        streams = {s["type"]: s for s in config["streams"]}
        self.assertEqual(streams["compressed_image"]["entity"], "/world/drone/perception/camera/color")
        self.assertEqual(streams["compressed_image"]["hz"], 12.0)
        self.assertEqual(streams["point_cloud2"]["entity"], "/world/drone/perception/lidar/cloud")
        self.assertEqual(streams["point_cloud2"]["max_points"], 20000)
        self.assertTrue(streams["odometry"]["trail"])
        self.assertTrue(streams["odometry"]["robot_body"])
        self.assertEqual(streams["odometry"]["robot_entity"], "/world/drone/state/robot")
        self.assertEqual(streams["odometry"]["max_trail_points"], 10000)

    def test_entity_is_normalized(self):
        config = normalize_config({
            "version": 1,
            "streams": [{"topic": "/a", "type": "path", "entity": "world/custom/"}],
        })
        self.assertEqual(config["streams"][0]["entity"], "/world/custom")

    def test_zero_streams_is_allowed(self):
        self.assertEqual(normalize_config({"version": 1, "streams": []})["streams"], [])


class LegacySchemaTest(unittest.TestCase):
    def test_flat_config_is_converted(self):
        config = normalize_config({
            "app": "ZeroAgent",
            "entity_prefix": "/world/drone",
            "image_topic": "/cam/color",
            "depth_topic": "/cam/depth",
            "camera_info_topic": "/cam/info@/world/drone/perception/camera",
            "cloud_topics": ["/lidar@/world/drone/perception/lidar/cloud"],
            "path_topics": ["/path@/world/drone/planning/path"],
            "odom_topic": "/odom",
            "marker_topics": ["/fov@/world/drone/planning/fov"],
            "marker_array_topics": ["/graph@/world/common/graph"],
            "cloud_hz": 4,
            "max_points": 1234,
            "robot_body": True,
        })
        self.assertEqual(config["rerun"]["app"], "ZeroAgent")
        streams = {s["type"]: s for s in config["streams"]}
        self.assertEqual(streams["compressed_image"]["entity"], "/world/drone/perception/camera/color")
        self.assertEqual(streams["camera_info"]["entity"], "/world/drone/perception/camera")
        self.assertEqual(streams["point_cloud2"]["hz"], 4.0)
        self.assertEqual(streams["point_cloud2"]["max_points"], 1234)
        self.assertTrue(streams["odometry"]["robot_body"])

    def test_mixed_schema_is_rejected(self):
        with self.assertRaises(ValueError):
            normalize_config({"version": 1, "streams": [], "image_topic": "/cam"})


class ValidationTest(unittest.TestCase):
    def test_empty_config_is_rejected(self):
        with self.assertRaises(ValueError):
            normalize_config({})

    def test_unknown_top_level_key_is_rejected(self):
        with self.assertRaises(ValueError):
            normalize_config({"version": 1, "streams": [], "image_topics": "/cam"})

    def test_unknown_stream_key_is_rejected(self):
        with self.assertRaises(ValueError):
            normalize_config({"version": 1, "streams": [
                {"topic": "/a", "type": "path", "freq": 5}
            ]})

    def test_invalid_stream_type_is_rejected(self):
        with self.assertRaises(ValueError):
            normalize_config({"version": 1, "streams": [
                {"topic": "/a", "type": "laser_scan"}
            ]})

    def test_empty_url_allowed_when_serving(self):
        config = normalize_config(
            {"version": 1, "rerun": {"serve": True, "url": ""}, "streams": []},
            environ={},
        )
        self.assertTrue(config["rerun"]["serve"])
        self.assertEqual(config["rerun"]["url"], "")

    def test_empty_url_rejected_when_connecting(self):
        with self.assertRaises(ValueError):
            normalize_config(
                {"version": 1, "rerun": {"url": ""}, "streams": []},
                environ={},
            )


class EnvironmentOverrideTest(unittest.TestCase):
    def test_global_env_overrides_config(self):
        config = normalize_config(
            {"version": 1, "rerun": {"app": "from-yaml"}, "streams": []},
            environ={"ROBOKIT_RERUN_APP": "from-env", "ROBOKIT_RERUN_URL": "x://y"},
        )
        self.assertEqual(config["rerun"]["app"], "from-env")
        self.assertEqual(config["rerun"]["url"], "x://y")

    def test_topic_env_replaces_first_stream_and_keeps_entity(self):
        config = normalize_config(
            {"version": 1, "streams": [{
                "topic": "/old", "type": "odometry",
                "entity": "/world/robot/odom", "robot_body": True,
            }]},
            environ={"ROBOKIT_RERUN_ODOM_TOPIC": "/new"},
        )
        stream = config["streams"][0]
        self.assertEqual(stream["topic"], "/new")
        self.assertEqual(stream["entity"], "/world/robot/odom")
        self.assertTrue(stream["robot_body"])

    def test_topic_env_appends_when_type_missing(self):
        config = normalize_config(
            {"version": 1, "streams": []},
            environ={"ROBOKIT_RERUN_ODOM_TOPIC": "/new"},
        )
        self.assertEqual(len(config["streams"]), 1)
        self.assertEqual(config["streams"][0]["type"], "odometry")
        self.assertEqual(config["streams"][0]["entity"], "/world/odom")

    def test_list_env_replaces_streams_and_inherits_options(self):
        config = normalize_config(
            {"version": 1, "streams": [
                {"topic": "/old", "type": "point_cloud2", "hz": 4, "max_points": 500},
            ]},
            environ={"ROBOKIT_RERUN_CLOUD_TOPICS": "/a /b"},
        )
        self.assertEqual([s["topic"] for s in config["streams"]], ["/a", "/b"])
        self.assertEqual(config["streams"][0]["hz"], 4.0)
        self.assertEqual(config["streams"][0]["max_points"], 500)

    def test_env_prefix_affects_default_entity(self):
        config = normalize_config(
            {"version": 1, "streams": [{"topic": "/p", "type": "path"}]},
            environ={"ROBOKIT_RERUN_ENTITY_PREFIX": "/world/drone"},
        )
        self.assertEqual(config["streams"][0]["entity"], "/world/drone/planning/path")


class FileTest(unittest.TestCase):
    def test_load_config_reads_yaml_and_environment(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bridge.yaml"
            path.write_text("version: 1\nstreams: []\n", encoding="utf-8")
            config = load_config(str(path), environ={"ROBOKIT_RERUN_APP": "env-app"})
            self.assertEqual(config["rerun"]["app"], "env-app")

    def test_write_config_json_round_trip(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "nested" / "config.json"
            config = normalize_config({"version": 1, "streams": []})
            write_config_json(config, str(out))
            self.assertTrue(out.is_file())
            self.assertIn('"streams": []', out.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
