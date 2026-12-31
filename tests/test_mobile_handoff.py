"""Local-only integration with a simulated automatic driver and recording SDK."""
import os
import time
import unittest
from threading import Event, Thread
from types import SimpleNamespace
from unittest.mock import Mock, patch

from tron2_pose_studio.station.mobile import MobileControl, ZERO, DRIVE


class HandoffTests(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch.dict(os.environ, TRON2_STOP_TOKEN="test"))
        self.requested, self.acked = Event(), Event()

        def stop(robot):
            self.requested.set()
            return self.acked.wait(.6) and self.confirmed

        self.confirmed = True
        self.hook = self.enterContext(patch("tron2_pose_studio.station.mobile.stop_sender", side_effect=stop))
        self.stop = Event()
        readings = Mock()
        readings.snapshot.return_value = {"base": {"status": "ok"}}
        ctrl = self.ctrl = MobileControl(SimpleNamespace(robot_id="test"), readings, lambda: True, self.stop)
        ctrl.mode, ctrl.checked = "dev", time.monotonic()
        self.calls = []
        self.enterContext(patch.object(ctrl, "check_mode"))
        self.client = Mock(accid="test", request=self.request)

    def request(self, title, data, **kwargs):
        self.calls.append((title, data))
        return {"accid": "test", "data": {"result": "success"}}

    def start(self):
        thread = Thread(target=self.ctrl.run, args=(self.client,), daemon=True)
        thread.start()
        self.addCleanup(thread.join, 1)
        self.addCleanup(self.ctrl.wake.set)
        self.addCleanup(self.stop.set)

    def send(self, op):
        self.ctrl.handle(dict(op=op, sent=int(time.time()*1000), serial=1, data=dict(ZERO, y=.4)))

    def wait(self, fn):
        end = time.monotonic() + .75
        while not fn() and time.monotonic() < end:
            time.sleep(.002)
        self.assertTrue(fn(), self.calls)

    def test_standalone_stop_uses_only_sdk(self):
        self.ctrl.paired = False
        self.ctrl.can_pair = False
        self.start()
        self.send("stop")
        self.wait(lambda: bool(self.calls))
        self.assertEqual(self.calls, [(DRIVE, ZERO)])
        self.hook.assert_not_called()

    def test_zero_does_not_wait_for_sender(self):
        self.start()
        self.send("stop")
        self.wait(lambda: bool(self.calls))
        self.assertTrue(self.ctrl.waiting)
        self.acked.set()
        self.wait(lambda: len(self.calls) == 2)
        self.assertEqual(self.calls, [(DRIVE, ZERO)] * 2)

    def test_steer_after_sender_exit_then_release(self):
        self.start()
        self.send("drive")
        self.wait(lambda: bool(self.calls))
        self.assertEqual(self.calls, [(DRIVE, ZERO)])
        self.send("renew")
        self.acked.set()
        self.wait(lambda: (DRIVE, dict(ZERO, y=.4)) in self.calls)
        self.hook.assert_called_once_with("test")
        self.send("release")
        self.wait(lambda: not self.ctrl.driving and not self.ctrl.zero_requested)
        self.assertEqual(self.calls[-1], (DRIVE, ZERO))

    def test_stop_while_waiting_cannot_replay_held_direction(self):
        self.start()
        self.send("drive")
        self.send("stop")
        self.send("renew")
        self.wait(lambda: bool(self.calls))
        self.acked.set()
        self.wait(lambda: not self.ctrl.waiting and not self.ctrl.zero_requested)
        self.assertTrue(all(x == (DRIVE, ZERO) for x in self.calls))

    def test_failed_takeover_keeps_zero_and_cancels_direction(self):
        self.start()
        self.confirmed = False
        self.send("drive")
        self.acked.set()
        self.wait(lambda: not self.ctrl.waiting and not self.ctrl.zero_requested)
        self.assertEqual(self.ctrl.sender_status, "unconfirmed")
        self.assertIsNone(self.ctrl.held)
        self.assertTrue(self.calls and all(x == (DRIVE, ZERO) for x in self.calls))

    def test_local_steering_after_episode_exit(self):
        import tempfile
        from pathlib import Path
        from tron2_pose_studio.station.handoff import local_drive_guard, stop_sender

        sn = "DACH_TRON2B_TEST"
        self.ctrl.args.robot_id = sn
        self.hook.side_effect = stop_sender
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch.dict(os.environ, HOME=str(root), TRON2_STOP_TOKEN=""))
        path = root / ".config/tron2-stop" / (sn + ".token")
        path.parent.mkdir(parents=True)
        path.write_text("a"*64)
        path.chmod(0o600)
        self.enterContext(patch("tron2_pose_studio.station.handoff.HTTPConnection",
                               side_effect=ConnectionRefusedError))
        self.start()
        with local_drive_guard(sn):
            self.send("stop")
            self.wait(lambda: not self.ctrl.waiting and not self.ctrl.zero_requested)
            self.assertEqual(self.ctrl.sender_status, "unconfirmed")
        self.send("drive")
        self.wait(lambda: (DRIVE, dict(ZERO, y=.4)) in self.calls)
        with self.assertRaises(BlockingIOError):
            local_drive_guard(sn)
        self.send("release")
        self.wait(lambda: self.ctrl.drive_guard is None)
        self.assertEqual(self.calls[-1], (DRIVE, ZERO))
        with local_drive_guard(sn):
            pass
