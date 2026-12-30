"""Mobile SDK and interlock regressions. All transports are in memory."""

from contextlib import redirect_stderr
from io import StringIO
from threading import Event, Thread
from time import monotonic, time
from unittest import TestCase
from unittest.mock import Mock, patch

from tron2_pose_studio.cli import parse_options
from tron2_pose_studio.station.boot import first_paint
from tron2_pose_studio.station.link import MobileClient
from tron2_pose_studio.station.mobile import DRIVE, POSITION, VELOCITY, ZERO, MobileControl, command
from tron2_pose_studio.station.sources import Sources

ID = "DACH_TRON2B_TEST"
FLAGS = ["--studio", "--enable-mobile", "--robot-id", ID, "--robot-host", "robot.invalid"]
X = {**ZERO, "x": 0.2}


class MobileCommands(TestCase):
    def test_cli(self):
        args = parse_options(FLAGS)
        self.assertTrue(args.mobile and args.enable_mobile and args.studio_sources)
        self.assertFalse(args.enable_motion)
        self.assertFalse(args.connect)
        self.assertTrue(parse_options(["--studio", "--mobile", "--offline"]).offline)
        for flags in (
            FLAGS + ["--read-only"],
            FLAGS + ["--enable-motion"],
            FLAGS + ["--offline"],
            FLAGS[:-2],
            FLAGS + ["--isaac-host", "remote"],
            ["--studio", "--enable-mobile"],
        ):
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                parse_options(flags)

    def test_single_entry_loading_screen(self):
        page = first_paint('<html><body><div id="root"></div></body></html>')
        self.assertLess(page.index('id="tron-boot"'), page.index('id="root"'))
        self.assertIn("html:not(.tron-ready)", page)
        with self.assertRaises(RuntimeError):
            first_paint("<html></html>")

    def test_no_other_motion_transport(self):
        client = MobileClient("robot.invalid", 5000, ID)
        client._ws = Mock()
        for title in (
            "request_twist",
            "request_movej",
            "request_set_limx_2fclaw_cmd",
            "request_robot_action",
            "request_servoj",
            "request_moveh",
            "request_movel",
            "request_movep",
        ):
            with self.assertRaises(RuntimeError):
                client._send_request(title, {}, "guid")
        client._ws.send.assert_not_called()

    def test_direct_sdk_mapping(self):
        for kind, data, title in (
            ("drive", {"x": 1.0, "y": -0.25, "yaw": 0.05}, DRIVE),
            ("velocity", {"velocity": -12.5, "duration": 800}, VELOCITY),
            ("position", {"position": 505.2, "duration": 0}, POSITION),
        ):
            self.assertEqual(command(kind, data, {"travel": 610}), (title, data))
        for kind, data in (
            ("drive", {"x": True, "y": 0, "yaw": 0}),
            ("drive", dict(X, y=1.01)),
            ("drive", dict(X, x=float("nan"))),
            ("drive", {"forward": 0.3}),
            ("position", {"position": -1, "duration": 1}),
            ("position", {"position": 601, "duration": 1}),
            ("velocity", {"velocity": 10, "duration": 0}),
            ("velocity", {"velocity": 10, "duration": 100.5}),
            ("velocity", {"velocity": 10, "duration": 1.0}),
            ("movej", {}),
        ):
            with self.assertRaises(ValueError):
                command(kind, data, {"travel": 600})

    def setUp(self):
        self.stop = Event()
        self.telemetry = Mock()
        self.telemetry.snapshot.return_value = {
            "base": {"status": "ok"},
            "lift": {"status": "ok", "travel": 610},
        }
        self.control = MobileControl(parse_options(FLAGS), self.telemetry, lambda: True, self.stop)
        self.control.mode, self.control.checked = "dev", monotonic()

    def message(self, op, serial=1, data=None):
        self.control.handle({"op": op, "sent": int(time() * 1000), "serial": serial, "data": data})

    def test_stale_wrong_and_replayed_events(self):
        c = self.control
        self.assertTrue(c.ready())
        self.assertNotIn("unlocked", c.state())
        c.handle({"op": "drive", "sent": int(time() * 1000) - 1000, "serial": 1, "data": X})
        self.assertIsNone(c.held)
        self.message("drive", data=X)
        self.assertEqual(c.held[0], X)
        self.message("release")
        self.message("renew")
        self.message("drive", data=X)
        self.assertIsNone(c.held)
        self.telemetry.snapshot.return_value["base"] = {"status": "stale"}
        self.message("drive", 2, X)
        self.assertIsNone(c.held)
        self.assertEqual(c.result, "stale")
        self.message("position", 3, {"position": 150, "duration": 2000})
        self.assertEqual(c.pending[:2], (POSITION, {"position": 150, "duration": 2000}))
        self.message("cancel")
        self.assertIsNone(c.pending)
        c.checked = monotonic() - 2
        self.message("position", 4, {"position": 120, "duration": 700})
        self.assertIsNone(c.pending)
        self.assertFalse(c.ready())

    def test_idle_session_never_sends_a_command(self):
        c = self.control
        client = Mock()
        with (
            patch.object(c, "check_mode"),
            patch.object(c.wake, "wait", side_effect=lambda _: self.stop.set()),
        ):
            c.run(client)
        client.request.assert_not_called()

    def test_mode_and_serial_identity(self):
        for sn, mode, state in [
            (ID, "controller_mode", "ST_IDLE"),
            ("different", "developer_mode", "ST_DEVED"),
            (ID, "developer_mode", "ST_IDLE"),
            (ID, "developer_mode", "ST_DEVED"),
        ]:

            def query(_, sn=sn, mode=mode, state=state):
                self.stop.set()
                return {"sn": sn, "working_mode": mode, "robot_state": state, "working_mode_valid": True}

            with patch("tron2_pose_studio.station.trial.controller_info", query):
                self.control.check_mode()
            self.stop.clear()
            self.assertEqual(
                self.control.ready(), sn == ID and mode == "developer_mode" and state == "ST_DEVED"
            )

    def test_duplicate_tabs_reported_until_both_connections_close(self):
        from tron2_pose_studio.reach.world import Scene

        src = Sources(parse_options(FLAGS), Scene("robot", "arm", ()), Mock())
        src.current = "robot"
        fake = Mock(peers={"a": 1, "b": 2}, access={"a": True, "b": True})
        fake.link.owner, fake.link.latest = "a", None
        fake.link.mobile_control.state.return_value = {"mode": "dev", "ready": False}
        for count, remove in [(2, fake.peers), (2, fake.access), (1, {})]:
            control = src.state(fake)["mobile"]["control"]
            self.assertEqual(control["viewers"], count)
            self.assertEqual(control["mode"], "dev")
            remove.pop("b", None)

    def test_wrong_owner_generation_and_extra_viewer(self):
        fake = Mock(peers={"a": 1, "b": 2}, access={"a": True, "b": True})
        fake.link.owner = "a"
        ctrl = fake.link.mobile_control
        src = Mock(generation=4, current="robot")
        src.busy.return_value = False
        for uid, gen in [("a", 4), ("b", 4), ("a", 3)]:
            Sources.action(src, fake, uid, [gen, "mobile", {}])
        ctrl.handle.assert_not_called()
        ctrl.cancel_input.assert_called_once()
        fake.peers.pop("b")
        Sources.action(src, fake, "a", [4, "mobile", {"op": "release"}])
        ctrl.handle.assert_called_once_with({"op": "release"})

    def test_explicit_zero_requires_ready_controller(self):
        self.control.mode = "not_dev"
        self.message("stop")
        self.assertFalse(self.control.zero_requested)
        self.control.mode = "dev"
        self.message("stop")
        self.assertTrue(self.control.zero_requested)
        self.message("drive", data=X)
        self.assertIsNone(self.control.held)

    def test_stop_on_release_expiry_error_and_disconnect(self):
        for reason in ("release", "expiry", "reject", "disconnect"):
            with self.subTest(reason=reason):
                self.setUp()
                c = self.control
                first, zero = Event(), Event()
                calls = []

                def request(title, data, *, calls=calls, zero=zero, first=first, reason=reason, **kwargs):
                    calls.append((title, data))
                    (zero if data == ZERO else first).set()
                    result = "fail_motor" if reason == "reject" and data != ZERO else "success"
                    return {"accid": ID, "data": {"result": result}}

                client = Mock(accid=ID, request=request)
                with patch.object(c, "check_mode"):
                    thread = Thread(target=c.run, args=(client,), daemon=True)
                    thread.start()
                    try:
                        self.message("drive", data=X)
                        self.assertTrue(first.wait(1))
                        if reason == "release":
                            self.message("release")
                        elif reason == "disconnect":
                            self.stop.set()
                        self.assertTrue(zero.wait(1))
                    finally:
                        self.stop.set()
                        c.cancel_input()
                        thread.join(1)
                self.assertFalse(thread.is_alive())
                self.assertEqual(calls[0], (DRIVE, X))
                self.assertEqual(calls[-1], (DRIVE, ZERO))
                if reason == "reject":
                    self.assertEqual(c.result, "fail_motor")
