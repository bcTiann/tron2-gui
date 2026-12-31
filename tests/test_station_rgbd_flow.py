"""Exercise the real two-pipe flow control without ROS or a robot."""

import io
import json
import os
import struct
import threading
import unittest

from tron2_pose_studio.station.rgbd import AcknowledgedReader, command
from tron2_pose_studio.station.rgbd_worker import BLOCK, Window


def packet(body=b""):
    meta = [{"name": "head", "jpeg": 3, "depth": len(body)}] if body else []
    header = json.dumps(meta).encode()
    return struct.pack("!I", len(header)) + header + (b"rgb" if body else b"") + body


class CameraFlow(unittest.TestCase):
    def test_worker_opt_in(self):
        self.assertIn("export STUDIO_RGBD_ACK=1", command("camera")[-1])

    def test_split_and_exact_blocks(self):
        for k in (BLOCK - 1, BLOCK, BLOCK + 1, 3 * BLOCK):
            body = b"a" * (2 * k - len(packet(b"a" * k)))
            self.assertEqual(len(packet(body)), k)
            feedback = io.BytesIO()
            reader = AcknowledgedReader(io.BytesIO(packet(body) + packet()), feedback)
            self.assertEqual(reader.next_packet()["head"][1:], (b"rgb", body))
            self.assertEqual(reader.next_packet(), {})
            self.assertEqual(feedback.getvalue(), b"+" * ((k + BLOCK - 1) // BLOCK + 1))

    def test_bounded_and_recovers(self):
        w = Window()
        for _ in range(20):
            w.update(.08)
        self.assertEqual(w.limit, 2)
        w.update(.015)
        self.assertEqual(w.limit, 2)
        for _ in range(20):
            w.update(.002)
        self.assertEqual(w.limit, 8)

    def test_eof(self):
        r, w = os.pipe()
        os.close(w)
        with os.fdopen(r, "rb") as pipe, self.assertRaises(EOFError):
            Window().send(io.BytesIO(), packet(), pipe.fileno())
        with self.assertRaises(EOFError):
            AcknowledgedReader(io.BytesIO(packet(b"abcd")[:-1]), io.BytesIO()).next_packet()

    def test_real_pipes(self):
        r, w = os.pipe()
        a, b = os.pipe()
        frames = [b"", b"x" * (BLOCK * 27 + 6), b"y" * BLOCK, b""]
        with os.fdopen(r, "rb") as src, os.fdopen(w, "wb") as out, os.fdopen(a, "rb") as inp, os.fdopen(b, "wb") as feedback:
            window = Window()
            done = []
            def send():
                for body in frames:
                    window.send(out, packet(body), inp.fileno())
                    done.append(True)
            thread = threading.Thread(target=send, daemon=True)
            thread.start()
            reader = AcknowledgedReader(src, feedback)
            for body in frames:
                got = reader.next_packet()
                if body:
                    self.assertEqual(got["head"][2], body)
                else:
                    self.assertFalse(got)
            thread.join(2)
            self.assertEqual(len(done), len(frames))
