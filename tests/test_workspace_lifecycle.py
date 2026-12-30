"""Headless startup and disconnect policy without any hardware or remote services."""

import io
import signal
from contextlib import redirect_stderr, redirect_stdout
from threading import Event
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from tron2_pose_studio import cli
from tron2_pose_studio.station.app import Station
from tron2_pose_studio.station.survey import Survey


class WorkspaceLifecycle(TestCase):
    def test_unopened_server_exits_without_loading_meshes(self):
        with (
            patch.object(cli, "_model_files", return_value=(None, None, None, None)),
            patch.object(cli, "load_visual_urdf") as load,
            patch("viser.ViserServer") as server,
            patch.object(signal, "signal"),
            patch.object(cli, "Event") as event,
            redirect_stdout(io.StringIO()),
        ):
            server.return_value.get_port.return_value = 8767
            event.return_value.wait.return_value = False
            cli.main(["--studio", "--offline", "--no-browser", "--idle-timeout", "15"])
            event.return_value.wait.assert_called_once_with(15)
            load.assert_not_called()
            server.return_value.stop.assert_called_once()

    def test_timeout_option(self):
        self.assertEqual(cli.parse_options(["--offline", "--studio"]).idle_timeout, 1800)
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            cli.parse_options(["--offline", "--studio", "--idle-timeout", "-1"])

    def test_forwarded_signal_during_wakeup_does_not_reenter_event_lock(self):
        handlers = {}
        server = Mock()
        server.get_port.return_value = 8767
        with (
            patch.object(signal, "signal", side_effect=handlers.__setitem__),
            patch.object(cli, "Event") as event,
            patch.object(cli, "load_visual_urdf") as load,
            redirect_stdout(io.StringIO()),
        ):
            wake = event.return_value

            def forward_once():
                if wake.set.call_count == 1:
                    handlers[signal.SIGTERM]()

            wake.set.side_effect = forward_once
            wake.wait.side_effect = lambda timeout: handlers[signal.SIGTERM]() or True
            args = cli.parse_options(["--studio", "--offline", "--no-browser"])
            cli.run_workspace(args, server, None, None, None)
            wake.set.assert_called_once_with()
            load.assert_not_called()

    def station(self):
        s = Station.__new__(Station)
        s.server = Mock()
        s.server.get_clients.return_value = {}
        s.idle_since, s.idle_timeout = None, 10
        s.link = SimpleNamespace(owner=None, busy=False, thread=None)
        s.program = SimpleNamespace(steps=[], pending=False)
        s.execution = None
        s.dirty = False
        s.peers, s.access = {}, {}
        return s

    def test_last_browser_and_reconnect_reset_deadline(self):
        s = self.station()
        self.assertFalse(s.idle_expired(10))
        s.peers["a"] = object()
        self.assertFalse(s.idle_expired(19))
        s.peers.clear()
        self.assertFalse(s.idle_expired(20))
        self.assertFalse(s.idle_expired(29))
        self.assertTrue(s.idle_expired(30))
        s.idle_timeout = 0
        self.assertFalse(s.idle_expired(1e6))

    def test_never_reap_live_jobs_or_edited_sequences(self):
        s = self.station()
        for obj, attr, value in (
            (s.link, "owner", "user"), (s.link, "busy", True), (s, "execution", object()),
            (s, "isaac", object()), (s, "sources", SimpleNamespace(sim=object())),
            (s.program, "steps", [object()]), (s, "dirty", True),
        ):
            with self.subTest(field=attr), patch.object(obj, attr, value):
                s.idle_since = 0
                self.assertFalse(s.idle_expired(100))
                self.assertIsNone(s.idle_since)

    def test_manual_pause_survives_reconnect(self):
        survey = Survey.__new__(Survey)
        survey.auto_paused = None
        job = survey.job = SimpleNamespace(pause=Event(), state="running")
        survey.set_unattended(True)
        self.assertTrue(job.pause.is_set())
        job.state = "paused"
        survey.set_unattended(False)
        self.assertEqual(job.state, "running")
        self.assertFalse(job.pause.is_set())
        job.pause.set()
        survey.set_unattended(True)
        survey.set_unattended(False)
        self.assertTrue(job.pause.is_set())
