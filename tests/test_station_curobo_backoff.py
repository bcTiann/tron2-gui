"""Exercise remote outage and recovery offline, without SSH or a robot."""

from importlib.util import find_spec
from threading import Event
from types import SimpleNamespace
from unittest import TestCase, skipUnless
from unittest.mock import Mock, patch

import numpy as np

from tron2_pose_studio.station import curobo


class BackoffTests(TestCase):
    def setUp(self):
        self.channel = self.enterContext(patch.object(curobo, "channel", curobo.Channel()))
        self.clock = self.enterContext(patch.object(curobo, "time")).monotonic
        self.clock.return_value = 0
        self.request_data = self.enterContext(patch.object(curobo, "request_data", return_value={"index": [0]}))
        self.popen = self.enterContext(patch.object(curobo.subprocess, "Popen", side_effect=OSError("offline")))
        self.enterContext(patch.dict(curobo.os.environ, TRON2_CUROBO_HOST="example", TRON2_CUROBO_DIR="worker"))
        self.cancel = Event()

    def attempt(self):
        return curobo.try_scan_chunk(None, None, [0], self.cancel)

    def test_backoff_recovery_and_new_outage(self):
        with self.assertLogs(curobo.log, "INFO") as logs:
            for attempts, delay in enumerate((5, 10, 20, 40, 80, 160, 300, 300), 1):
                self.assertIsNone(self.attempt())
                self.clock.return_value += delay - 0.1
                self.assertIsNone(self.attempt())
                self.assertEqual(self.popen.call_count, attempts)
                self.assertEqual(self.request_data.call_count, attempts)
                self.clock.return_value += 0.1
            self.assertEqual(len(logs.records), 1)
            with patch.object(curobo, "scan_chunk", return_value={0: "ok"}):
                self.assertEqual(self.attempt(), {0: "ok"})
            self.assertEqual(self.channel.retry_at, 0)
            self.assertIsNone(self.attempt())
            self.assertEqual(self.channel.retry_at, self.clock.return_value + 5)
        self.assertEqual([r.levelname for r in logs.records], ["WARNING", "INFO", "WARNING"])

    def test_cancel_does_not_trigger_backoff(self):
        self.cancel.set()
        with self.assertRaises(curobo.CancelledError):
            self.attempt()
        self.cancel.clear()
        with patch.object(curobo, "scan_chunk", side_effect=curobo.CancelledError):
            with self.assertRaises(curobo.CancelledError):
                self.attempt()
        self.assertEqual(self.channel.retry_at, 0)
        self.popen.assert_not_called()

    @skipUnless(find_spec("ompl"), "Requires reach")
    def test_missing_points_use_local_solver_and_keep_cache_separate(self):
        from tron2_pose_studio.station import scan

        layout = scan.Layout(low=(0, 0, 0), high=(10, 1, 1))
        task = SimpleNamespace(limits=curobo.CURRENT, scene=SimpleNamespace(height=0, retraction_mm=None))
        solver = SimpleNamespace(delta=np.zeros(3), origin=np.zeros(3), radius=1)
        cache = Mock()
        hit = dict(A=True, B=True, C=False, status="preview")
        miss = dict(A=False, B=False, C=False, status="no_ik")
        cache.get.side_effect = lambda key, point: hit if key == "gpu" and point[0] == 0 else None
        with (
            patch.object(scan, "Cache", return_value=cache),
            patch.object(scan, "library", return_value=None),
            patch.object(scan, "solver", return_value=solver),
            patch.object(scan, "cache_id", return_value="local"),
            patch.object(curobo, "endpoint_id", return_value="gpu"),
            patch.object(scan, "compute", return_value=miss) as compute,
            self.assertLogs(curobo.log, "WARNING") as logs,
        ):
            for _ in range(2):
                job = scan.Scan("", task, layout, (0, 0, 0))
                job.run(lambda current, *args: current.update(*args))
                self.assertEqual(job.state, "complete")
                self.assertEqual(job.backend, "fallback")
                self.assertEqual(job.hits, 1)
                self.assertEqual(job.rows.tolist(), [[scan.DONE | scan.A | scan.B, scan.DONE]])
                cache.put_many.assert_called_with("local", {(10, 0, 0): miss})
        self.assertEqual(len(logs.records), 1)
        self.assertEqual(compute.call_count, 2)
        self.popen.assert_called_once()
