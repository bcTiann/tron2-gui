"""Exercise interpreter shutdown with one queued depth scan, without camera hardware."""
from concurrent.futures import CancelledError, ThreadPoolExecutor
import subprocess
import sys
from threading import Barrier, Event
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from tron2_pose_studio.station.depth_volume import Volume
from tron2_pose_studio.station.vision import Vision


def close_during_export():
    vision = Vision(SimpleNamespace(rgbd_snapshot=None, rgbd_profile=None), None, None, None)
    vision._worker = ThreadPoolExecutor(1)
    vision._cameras = pool = ThreadPoolExecutor(3)
    volume = Volume()
    running = Barrier(4, timeout=5)
    release = Event()
    queued = Event()
    submit = pool.submit

    def scan(*args):
        running.wait()
        release.wait(5)

    def schedule(fn, i):
        future = submit(fn, i)
        if i == 3:
            queued.set()
        return future

    with patch("tron2_pose_studio.station.depth_volume.library", return_value=SimpleNamespace(export_depth=scan)), \
            patch.object(pool, "submit", schedule):
        future = vision._job = vision._worker.submit(
            volume.export, {}, vision.section_pose, 1, {}, 0, 1, pool
        )
        try:
            running.wait()
            if not queued.wait(5):
                raise AssertionError("Fourth scan was never queued")
            vision.close()
        finally:
            release.set()
        try:
            future.result(timeout=3)
        except CancelledError:
            return
        raise AssertionError("Shutdown should have cancelled the queued scan")


class CloudShutdownTests(TestCase):
    def test_close_with_queued_scan_exits(self):
        # Isolate the interpreter so a regression cannot hang the whole test suite.
        subprocess.run([sys.executable, "-B", __file__], timeout=15, check=True)


if __name__ == "__main__":
    close_during_export()
