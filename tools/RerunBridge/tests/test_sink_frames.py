import socket
import struct
import types
import unittest
from unittest import mock

import numpy as np
import rerun as rr

from frame_protocol import send_frame
from rerun_sink import (
    OdomTrail,
    ServerHealth,
    build_archetype,
    build_blueprint,
    marker_archetype,
    probe_server,
    pump_connection,
    resolve_settings,
    retry_connect,
    serve_stream,
    world_frame_mismatch,
)


def _marker_header(**overrides):
    header = {
        "kind": "marker",
        "stamp": [0, 0],
        "frame_id": "world",
        "ns": "fov",
        "id": 1,
        "type": 4,
        "action": 0,
        "position": [0.0, 0.0, 0.0],
        "orientation": [0.0, 0.0, 0.0, 1.0],
        "scale": [1.0, 1.0, 1.0],
        "color": [0.0, 1.0, 0.0, 1.0],
        "text": "",
        "point_count": 2,
        "color_count": 0,
    }
    header.update(overrides)
    return header


class SinkFramesTest(unittest.TestCase):
    def test_color_returns_encoded_image(self):
        entity, archetype = build_archetype(
            {"kind": "color", "media_type": "image/jpeg"}, b"\xff\xd8jpeg"
        )
        self.assertEqual(entity, "/world/perception/camera/color")
        self.assertIsInstance(archetype, rr.EncodedImage)

    def test_custom_entity_prefix(self):
        entity, _ = build_archetype(
            {"kind": "color", "media_type": "image/jpeg"},
            b"\xff\xd8x",
            entity_prefix="/world/drone",
        )
        self.assertEqual(entity, "/world/drone/perception/camera/color")

    def test_camera_info_returns_pinhole(self):
        header = {
            "kind": "camera_info",
            "width": 640,
            "height": 480,
            "fx": 618.6,
            "fy": 618.6,
            "cx": 320.0,
            "cy": 240.0,
            "base": "/world/drone/perception/camera",
        }
        entity, archetype = build_archetype(header, b"", entity_prefix="/world/drone")
        self.assertEqual(entity, "/world/drone/perception/camera")
        self.assertIsInstance(archetype, rr.Pinhole)

    def test_camera_info_defaults_to_camera_parent(self):
        entity, _ = build_archetype(
            {
                "kind": "camera_info",
                "width": 640,
                "height": 480,
                "fx": 618.6,
                "fy": 618.6,
                "cx": 320.0,
                "cy": 240.0,
            },
            b"",
            entity_prefix="/world/drone",
        )
        self.assertEqual(entity, "/world/drone/perception/camera")

    def test_blueprint_uses_the_entity_prefix(self):
        import rerun.blueprint as rrb

        blueprint = build_blueprint("/world", entity_prefix="/world/drone")
        root = blueprint.root_container
        self.assertIsInstance(root, rrb.Horizontal)
        self.assertEqual(root.contents[1].origin, "/world/drone/perception/camera/color")

    def test_depth_returns_depth_image(self):
        payload = np.array([[100, 200], [300, 400]], dtype="<u2").tobytes()
        entity, archetype = build_archetype(
            {"kind": "depth", "width": 2, "height": 2}, payload
        )
        self.assertEqual(entity, "/world/perception/camera/depth")
        self.assertIsInstance(archetype, rr.DepthImage)

    def test_cloud_returns_points3d(self):
        points = np.array([[0, 0, 0, 0], [1, 1, 1, 100]], dtype="<f4")
        entity, archetype = build_archetype(
            {"kind": "cloud", "point_count": 2}, points.tobytes()
        )
        self.assertEqual(entity, "/world/perception/lidar/cloud")
        self.assertIsInstance(archetype, rr.Points3D)

    def test_cloud_uses_an_explicit_base(self):
        points = np.array([[0, 0, 0, 0]], dtype="<f4")
        entity, _ = build_archetype(
            {
                "kind": "cloud",
                "base": "/world/drone/perception/rog_map/inf_occ",
                "point_count": 1,
            },
            points.tobytes(),
        )
        self.assertEqual(entity, "/world/drone/perception/rog_map/inf_occ")

    def test_path_returns_line_strip(self):
        points = np.array([[0, 0, 0], [1, 0, 0]], dtype="<f4")
        entity, archetype = build_archetype(
            {
                "kind": "path",
                "base": "/world/drone/planning/path",
                "point_count": 2,
            },
            points.tobytes(),
        )
        self.assertEqual(entity, "/world/drone/planning/path")
        self.assertIsInstance(archetype, rr.LineStrips3D)

    def test_unknown_kind_raises(self):
        with self.assertRaises(ValueError):
            build_archetype({"kind": "imu"}, b"")

    def test_retry_connect_retries_until_success(self):
        calls = []

        def connect():
            calls.append(1)
            if len(calls) < 3:
                raise RuntimeError("server not ready")
            return "stream"

        self.assertEqual(
            retry_connect(connect, delay=0.0, sleep=lambda _: None), "stream"
        )
        self.assertEqual(len(calls), 3)

    def test_probe_server_raises_when_nothing_listens(self):
        with self.assertRaises(OSError):
            probe_server("rerun+http://127.0.0.1:1/proxy", timeout=0.2)

    def test_probe_server_accepts_listener(self):
        with socket.socket() as server:
            server.bind(("127.0.0.1", 0))
            server.listen(1)
            probe_server(
                "rerun+http://127.0.0.1:%d/proxy" % server.getsockname()[1],
                timeout=0.2,
            )

    def test_server_health_clears_and_recovers(self):
        state = {"up": False}

        def probe(_url):
            if not state["up"]:
                raise OSError("no server")

        health = ServerHealth("rerun+http://127.0.0.1:1/proxy", probe=probe)
        self.assertFalse(health.check())
        state["up"] = True
        self.assertTrue(health.check())

    def test_blueprint_is_one_tab_with_lidar_and_gsplat_side_by_side(self):
        import rerun.blueprint as rrb

        blueprint = build_blueprint()
        root = blueprint.root_container
        self.assertIsInstance(root, rrb.Horizontal)
        views = root.contents
        self.assertEqual(views[0].origin, "/world")
        self.assertEqual(views[1].origin, "/world/perception/camera/color")

    def test_serve_stream_keeps_a_saved_viewer_layout_active(self):
        recording = mock.Mock()
        with (
            mock.patch("rerun.init"),
            mock.patch("rerun.connect_grpc"),
            mock.patch("rerun.get_global_data_recording", return_value=recording),
            mock.patch("rerun_sink.probe_server"),
        ):
            serve_stream("rerun+http://127.0.0.1:9877/proxy", None, "robokit")
        recording.send_blueprint.assert_called_once()
        self.assertIs(recording.send_blueprint.call_args.kwargs.get("make_active"), False)

    def test_world_frame_mismatch_accepts_world(self):
        self.assertIsNone(world_frame_mismatch({"frame_id": "world"}))
        self.assertIsNone(world_frame_mismatch({"frame_id": "/world"}))
        self.assertIsNone(world_frame_mismatch({}))

    def test_world_frame_mismatch_reports_odom(self):
        self.assertEqual(world_frame_mismatch({"frame_id": "odom"}), "odom")

    def test_serve_stream_passes_recording_identity(self):
        recording = mock.Mock()
        with (
            mock.patch("rerun.init") as init,
            mock.patch("rerun.connect_grpc"),
            mock.patch("rerun.get_global_data_recording", return_value=recording),
            mock.patch("rerun_sink.probe_server"),
        ):
            serve_stream(
                "rerun+http://127.0.0.1:9877/proxy",
                None,
                "ZeroAgent",
                "123e4567-e89b-42d3-a456-426614174000",
            )
        self.assertEqual(init.call_args.args[0], "ZeroAgent")
        self.assertEqual(
            init.call_args.kwargs["recording_id"],
            "123e4567-e89b-42d3-a456-426614174000",
        )

    def test_pump_connection_returns_on_reset(self):
        received = []
        server, client = socket.socketpair()
        try:
            send_frame(client, {"kind": "color"}, b"jpeg")
            client.sendall(b"RBK1" + (2).to_bytes(4, "big") + (100).to_bytes(4, "big"))
            client.setsockopt(
                socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0)
            )
            client.close()
            logged = pump_connection(server, lambda _entity, _archetype: received.append(1))
            self.assertEqual(logged, 1)
            self.assertEqual(len(received), 1)
        finally:
            server.close()


class OdomMarkerSinkTest(unittest.TestCase):
    def test_odom_trail_accumulates(self):
        trail = OdomTrail()
        updates = trail.update({"kind": "odom", "position": [1.0, 2.0, 3.0]})
        updates += trail.update({"kind": "odom", "position": [4.0, 5.0, 6.0]})
        entities = [entity for entity, _ in updates]
        self.assertIn("/world/odom/pos", entities)
        self.assertIn("/world/odom/trail", entities)
        trails = [a for e, a in updates if e == "/world/odom/trail"]
        self.assertIsInstance(trails[-1], rr.LineStrips3D)

    def test_custom_odom_prefix(self):
        trail = OdomTrail(entity_base="/world/drone/odom")
        updates = trail.update({"kind": "odom", "position": [1.0, 2.0, 3.0]})
        entities = [entity for entity, _ in updates]
        self.assertIn("/world/drone/odom/pos", entities)
        self.assertIn("/world/drone/odom/trail", entities)

    def test_robot_body_from_odom(self):
        trail = OdomTrail(
            entity_base="/world/drone/odom",
            robot_body=True,
            robot_entity="/world/drone/state/robot",
        )
        updates = trail.update(
            {
                "kind": "odom",
                "position": [1.0, 2.0, 3.0],
                "orientation": [0.0, 0.0, 0.0, 1.0],
            }
        )
        entities = [entity for entity, _ in updates]
        self.assertIn("/world/drone/state/robot", entities)
        self.assertIn("/world/drone/state/robot/body", entities)
        self.assertIn("/world/drone/state/robot/heading", entities)

    def test_line_strip_marker(self):
        payload = np.array([[0, 0, 0], [1, 0, 0]], dtype="<f4").tobytes()
        entity, archetype = marker_archetype(_marker_header(), payload)
        self.assertEqual(entity, "/world/markers/fov/1")
        self.assertIsInstance(archetype, rr.LineStrips3D)

    def test_custom_marker_prefix(self):
        payload = np.array([[0, 0, 0], [1, 0, 0]], dtype="<f4").tobytes()
        entity, _ = marker_archetype(
            _marker_header(), payload, entity_prefix="/world/drone"
        )
        self.assertEqual(entity, "/world/drone/markers/fov/1")

    def test_marker_uses_an_explicit_single_base(self):
        payload = np.array([[0, 0, 0], [1, 0, 0]], dtype="<f4").tobytes()
        entity, _ = marker_archetype(
            _marker_header(base="/world/drone/planning/fov"), payload
        )
        self.assertEqual(entity, "/world/drone/planning/fov")

    def test_marker_array_uses_base_and_namespace(self):
        payload = np.array([[0, 0, 0], [1, 0, 0]], dtype="<f4").tobytes()
        entity, _ = marker_archetype(
            _marker_header(
                base="/world/common/graph_nav/skeleton",
                marker_array=True,
            ),
            payload,
        )
        self.assertEqual(entity, "/world/common/graph_nav/skeleton/fov/1")

    def test_arrow_marker(self):
        payload = np.array([[0, 0, 0], [1, 0, 0]], dtype="<f4").tobytes()
        entity, archetype = marker_archetype(_marker_header(type=0), payload)
        self.assertEqual(entity, "/world/markers/fov/1")
        self.assertIsInstance(archetype, rr.Arrows3D)

    def test_marker_array_delete_all_clears_base(self):
        entity, archetype = marker_archetype(
            _marker_header(
                base="/world/common/graph_nav/graph",
                marker_array=True,
                action=3,
            ),
            b"",
        )
        self.assertEqual(entity, "/world/common/graph_nav/graph")
        self.assertIsInstance(archetype, rr.Clear)

    def test_line_strip_uses_per_point_colors(self):
        points = np.array([[0, 0, 0], [1, 0, 0], [2, 0, 0]], dtype="<f4")
        colors = np.array(
            [[1.0, 0.0, 0.0, 1.0], [0.0, 1.0, 0.0, 1.0], [0.0, 0.0, 1.0, 1.0]],
            dtype="<f4",
        )
        header = _marker_header(
            color=[0.0, 0.0, 0.0, 0.0], point_count=3, color_count=3
        )
        entity, archetype = marker_archetype(
            header, points.tobytes() + colors.tobytes()
        )
        self.assertIsInstance(archetype, rr.LineStrips3D)
        self.assertEqual(len(archetype.colors), 2)

    def test_cube_list_marker(self):
        payload = np.array([[0, 0, 0], [1, 1, 1]], dtype="<f4").tobytes()
        entity, archetype = marker_archetype(_marker_header(type=6), payload)
        self.assertIsInstance(archetype, rr.Boxes3D)

    def test_delete_marker_clears(self):
        entity, archetype = marker_archetype(_marker_header(action=2), b"")
        self.assertIsInstance(archetype, rr.Clear)

    def test_unsupported_text_marker_raises(self):
        with self.assertRaises(ValueError):
            marker_archetype(_marker_header(type=9), b"")

    def test_pump_connection_logs_odom_trail(self):
        received = []
        server, client = socket.socketpair()
        try:
            send_frame(
                client,
                {
                    "kind": "odom",
                    "position": [0.0, 0.0, 0.0],
                    "orientation": [0, 0, 0, 1],
                },
            )
            client.shutdown(socket.SHUT_WR)
            logged = pump_connection(
                server,
                lambda entity, archetype: received.append(entity),
                trails={},
            )
            self.assertGreaterEqual(logged, 2)
            self.assertIn("/world/odom/trail", received)
        finally:
            client.close()
            server.close()


class MultiTrailTest(unittest.TestCase):
    def test_odom_trails_are_independent_per_base(self):
        trails = {}
        server, client = socket.socketpair()
        try:
            send_frame(client, {"kind": "odom", "base": "/a/odom", "position": [0.0, 0.0, 0.0]})
            send_frame(client, {"kind": "odom", "base": "/b/odom", "position": [1.0, 1.0, 1.0]})
            client.shutdown(socket.SHUT_WR)
            received = []
            pump_connection(server, lambda entity, archetype: received.append(entity), trails=trails)
            self.assertIn("/a/odom/pos", received)
            self.assertIn("/b/odom/pos", received)
            self.assertEqual(set(trails), {"/a/odom", "/b/odom"})
        finally:
            client.close()
            server.close()

    def test_same_base_shares_one_trail(self):
        trails = {}
        server, client = socket.socketpair()
        try:
            send_frame(client, {"kind": "odom", "base": "/a/odom", "position": [0.0, 0.0, 0.0]})
            send_frame(client, {"kind": "odom", "base": "/a/odom", "position": [1.0, 0.0, 0.0]})
            client.shutdown(socket.SHUT_WR)
            received = []
            pump_connection(server, lambda entity, archetype: received.append(entity), trails=trails)
            self.assertEqual(set(trails), {"/a/odom"})
            self.assertEqual(received.count("/a/odom/trail"), 2)
        finally:
            client.close()
            server.close()

    def test_odom_trail_disabled_clears_once(self):
        trail = OdomTrail(entity_base="/world/odom", trail=False)
        first = trail.update({"kind": "odom", "position": [0.0, 0.0, 0.0]})
        second = trail.update({"kind": "odom", "position": [1.0, 1.0, 1.0]})
        self.assertIn("/world/odom/trail", [entity for entity, _ in first])
        self.assertIsInstance(dict(first)["/world/odom/trail"], rr.Clear)
        self.assertNotIn("/world/odom/trail", [entity for entity, _ in second])

    def test_robot_entity_is_independent_of_odom_base(self):
        trail = OdomTrail(
            entity_base="/world/drone/odom",
            robot_body=True,
            robot_entity="/world/drone/state/robot",
        )
        updates = trail.update({"kind": "odom", "position": [1.0, 2.0, 3.0]})
        self.assertIn("/world/drone/state/robot", [entity for entity, _ in updates])
        self.assertIn("/world/drone/odom/pos", [entity for entity, _ in updates])


class BlueprintModeTest(unittest.TestCase):
    def test_blueprint_auto_uses_camera_stream(self):
        import rerun.blueprint as rrb
        blueprint = build_blueprint(
            "/world",
            [{"type": "compressed_image", "entity": "/world/drone/camera/color", "enabled": True}],
        )
        root = blueprint.root_container
        self.assertIsInstance(root, rrb.Horizontal)
        self.assertEqual(root.contents[1].origin, "/world/drone/camera/color")

    def test_blueprint_auto_without_camera_has_only_3d(self):
        import rerun.blueprint as rrb
        blueprint = build_blueprint(
            "/world",
            [{"type": "point_cloud2", "entity": "/world/drone/lidar", "enabled": True}],
        )
        root = blueprint.root_container
        self.assertIsInstance(root, rrb.Tabs)
        self.assertEqual(len(root.contents), 1)
        self.assertIsInstance(root.contents[0], rrb.Spatial3DView)

    def test_blueprint_none_returns_none(self):
        self.assertIsNone(build_blueprint("/world", [], mode="none"))

    def test_serve_stream_none_skips_blueprint(self):
        recording = mock.Mock()
        with (
            mock.patch("rerun.init"),
            mock.patch("rerun.connect_grpc"),
            mock.patch("rerun.get_global_data_recording", return_value=recording),
            mock.patch("rerun_sink.probe_server"),
        ):
            serve_stream("rerun+http://127.0.0.1:9877/proxy", None, "app", blueprint_mode="none")
        recording.send_blueprint.assert_not_called()

    def test_resolve_settings_cli_overrides_config(self):
        args = types.SimpleNamespace(
            url=None, serve=False, serve_port=None, app="cli-app", recording_id=None,
            entity_prefix=None, world_root=None, blueprint=None, listen=None,
            robot_body=False,
        )
        config = {"rerun": {"app": "yaml-app"}, "ros": {"sink": "127.0.0.1:1"}, "streams": []}
        settings = resolve_settings(args, config)
        self.assertEqual(settings["app"], "cli-app")
        self.assertEqual(settings["listen"], "127.0.0.1:1")

    def test_resolve_settings_no_config_keeps_legacy_camera(self):
        import rerun.blueprint as rrb

        args = types.SimpleNamespace(
            url=None, serve=False, serve_port=None, app=None, recording_id=None,
            entity_prefix=None, world_root=None, blueprint=None, listen=None,
            robot_body=False,
        )
        settings = resolve_settings(args, None)
        self.assertIsNone(settings["streams"])
        blueprint = build_blueprint(
            settings["world_root"],
            settings["streams"],
            settings["blueprint"],
            settings["entity_prefix"],
        )
        root = blueprint.root_container
        self.assertIsInstance(root, rrb.Horizontal)
        self.assertEqual(root.contents[1].origin, "/world/perception/camera/color")

    def test_resolve_settings_empty_config_has_no_streams(self):
        args = types.SimpleNamespace(
            url=None, serve=False, serve_port=None, app=None, recording_id=None,
            entity_prefix=None, world_root=None, blueprint=None, listen=None,
            robot_body=False,
        )
        settings = resolve_settings(args, {"rerun": {}, "ros": {}, "streams": []})
        self.assertEqual(settings["streams"], [])


if __name__ == "__main__":
    unittest.main()
