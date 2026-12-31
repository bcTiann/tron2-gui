"""In-memory WebSocket peer. Exercises the real SDK receive loop without a network."""

import json
from contextlib import redirect_stderr
from io import StringIO
from queue import Queue
from threading import Event
from time import monotonic
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from tron2_pose_studio.cli import parse_options
from tron2_pose_studio.reach.world import Scene
from tron2_pose_studio.station.link import CLAW, JOINT, Link, MobileMonitor, Monitor
from tron2_pose_studio.station.mobile import BASE, LIFT, Telemetry, unpack
from tron2_pose_studio.station.sources import Sources

ID = "DACH_TRON2A_TEST"
ARGS = ["--studio", "--studio-sources", "--mobile", "--robot-host", "robot.invalid", "--robot-id", ID]


def response(**data):
    return {"accid": ID, "data": {"result": "success", "timestamp": 42, **data}}


class Socket:
    def __init__(self):
        self.rx = Queue()
        self.rx.put(json.dumps(dict(response(sw_version="2.8.7"), title="notify_robot_info")))
        self.sent = []

    def send(self, payload):
        p = json.loads(payload)
        title = p["title"]
        self.sent.append(title)
        data = {
            JOINT: {"q": [0.0] * 16},
            CLAW: {"left_opening": 24, "right_opening": 7},
            LIFT: {"position": 200.3, "q": -254.4},
            BASE: {"linear_x": -0.028, "angular_z": 0},
        }[title]
        self.rx.put(
            json.dumps(
                dict(
                    response(**data, timestamp=monotonic() * 1000),
                    guid=p["guid"],
                    title=title.replace("request_", "response_"),
                )
            )
        )

    def recv(self):
        return self.rx.get(timeout=3)

    def close(self):
        self.rx.put("")


class Mobile(TestCase):
    def test_readonly_explicit(self):
        for flags in [[], ["--enable-motion"], ["--offline"]]:
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                parse_options(ARGS + flags)
        self.assertFalse(parse_options(ARGS + ["--read-only"]).enable_motion)

    def test_transport_allowlist(self):
        for cls in (Monitor, MobileMonitor):
            client = cls("robot.invalid", 5000, ID)
            client._ws = Mock()
            for title in (
                "request_chassis_move",
                "request_twist",
                "request_set_lifter_velocity",
                "request_set_lifter_position",
                "request_movej",
                "request_moveh",
                "request_set_limx_2fclaw_cmd",
            ):
                with self.assertRaises(RuntimeError):
                    client._send_request(title, {}, "test")
            for title in (BASE, LIFT):
                with self.assertRaises(RuntimeError):
                    client._send_request(title, {"foo": 1}, "test")
                if cls is Monitor:
                    with self.assertRaises(RuntimeError):
                        client._send_request(title, {}, "test")
            client._ws.send.assert_not_called()

    def test_bad_values_and_legacy(self):
        self.assertEqual(unpack(BASE, response(data=[0, -0.7]), ID)["wz"], -0.7)
        self.assertEqual(unpack(BASE, response(data=[0, 0], linear_x=1, angular_z=2), ID)["vx"], 1)
        for title, packet in [
            (BASE, response(data=[True, 1])),
            (BASE, response(data=[0])),
            (LIFT, response(position=float("nan"))),
            (LIFT, response(q=3)),
            (BASE, response(linear_x=0, angular_z=None)),
            (LIFT, response(position=0, timestamp=None)),
            (LIFT, dict(response(position=4), accid="wrong")),
        ]:
            with self.assertRaises(ValueError):
                unpack(title, packet, ID)

    def test_stale_and_missing(self):
        t = Telemetry()
        client = Mock(accid=ID)
        client.request.side_effect = [
            response(position=5),
            response(position=5),
            response(result="fail_no_data"),
            TimeoutError(),
            response(position=6, timestamp=43),
        ]
        with patch("tron2_pose_studio.station.mobile.monotonic", return_value=10) as clock:
            t.sample(client, "lift", LIFT)
            clock.return_value = 13
            t.sample(client, "lift", LIFT)
            self.assertEqual(t.snapshot()["lift"], {"status": "stale"})
            t.sample(client, "base", BASE)
            self.assertEqual(t.snapshot()["base"], {"status": "empty"})
            t.sample(client, "lift", LIFT)
            self.assertEqual(t.snapshot()["lift"], {"status": "timeout"})
            t.sample(client, "lift", LIFT)
            self.assertEqual(t.snapshot()["lift"]["mm"], 6)

    def test_session_to_gui_and_disconnect(self):
        args = parse_options(ARGS + ["--read-only"])
        sock, ready = Socket(), Event()
        scene = Scene("robot", "arm", ())
        source = Sources(args, scene, Mock())
        source.current = "robot"

        def post(key, msg):
            if key == "feedback":
                link.accept(*msg)
                if len(msg[1].mobile) == 2:
                    ready.set()

        with patch("tron2_pose_studio.client.websocket.create_connection", return_value=sock) as connect:
            link = Link(args, post, lambda uid: True)
            connect.assert_not_called()
            link.connect("test", scene)
            try:
                self.assertTrue(ready.wait(2))
                self.assertTrue(link.latest.verified)
                self.assertEqual(len(link.latest.pose.q), 16)
                self.assertEqual(link.latest.pose.claws, (24, 7))
                state = source.state(Mock(link=link))["mobile"]
                self.assertEqual(state["version"], "2.8.7")
                self.assertEqual(state["lift"]["mm"], 200.3)
                self.assertEqual(state["base"], {"status": "ok", "vx": -0.028, "wz": 0})
                self.assertEqual(set(sock.sent), {JOINT, CLAW, BASE, LIFT})
            finally:
                link.close()
                link.thread.join(2)
            self.assertFalse(link.thread.is_alive())
            self.assertEqual(source.state(Mock(link=link))["mobile"], {"unavailable": True})
            source.current = "none"
            self.assertEqual(source.state(Mock(link=link))["mobile"], {"unavailable": True})


class MobileGeometry(TestCase):
    def test_mobile_visual_assembly(self):
        from tron2_pose_studio import assets, cli
        from tron2_pose_studio.client import PROTOCOL_JOINT_NAMES
        from tron2_pose_studio.station.mount import geometry

        cache = assets.CACHE.parent / assets.MOBILE_COMMIT / "DAM_TRON2B"
        if not (cache / "meshes/head_pitch_Link.STL").exists():
            self.skipTest("Run tron2-gui --mobile --fetch-model to check the pinned model")
        v = assets.full_model(assets.CACHE)[0]
        # This test must never fetch assets on its own.
        with patch.object(assets, "urlopen", side_effect=AssertionError("Offline test")):
            root = assets.mobile_model()
        urdf = cli.load_visual_urdf(v, v, reach=True, mobile=root)
        self.assertTrue(set(PROTOCOL_JOINT_NAMES).issubset(urdf.joint_map))
        self.assertFalse({"base_2_Link", "base_3_Link", "chassis_Link"}.intersection(urdf.link_map))
        self.assertIn("grasper_L_drive_Joint", urdf.joint_map)
        self.assertIn("grasper_R_drive_Joint", urdf.joint_map)
        for points, faces in geometry(root).values():
            self.assertGreater(len(points), 0)
            self.assertGreater(len(faces), 0)

        from tron2_pose_studio.station.mount import MountVisual

        client = Mock()
        client.scene.add_frame.side_effect = lambda name, **opts: SimpleNamespace(name=name, **opts)
        mount = MountVisual(client.scene, root, urdf)
        pose = (0.0,) * 16 + (50, 50)
        before = urdf.cfg.copy()
        mount.preview(client, "one", 7, 350, urdf)
        mount.preview(client, "two", 7, 500, urdf)
        data = dict(status="ok", mm=450, travel=610)
        mount.update(data, True)
        mount.draw_previews(7, False, data, pose, True)
        a, b = mount.previews.values()
        self.assertEqual(a.root.position, (0, 0, -0.1))
        self.assertEqual(b.root.position, (0, 0, 0.05))
        self.assertEqual(mount.lower.position, (0, 0, 0.16))
        self.assertTrue((urdf.cfg == before).all())
        mount.draw_previews(7, False, dict(data, mm=350), pose, True)
        self.assertFalse(a.root.visible)
        self.assertTrue(b.root.visible)
        mount.draw_previews(7, False, {"status": "empty"}, pose, True)
        self.assertFalse(b.root.visible)
        mount.preview(client, "one", 7, 400, urdf)
        mount.draw_previews(8, False, data, pose, True)
        self.assertIsNone(a.target)
