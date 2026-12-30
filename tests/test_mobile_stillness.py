"""Synthetic encoder and joint velocity feedback, without a hardware connection."""

from dataclasses import replace
from time import monotonic
from unittest import TestCase

from tron2_pose_studio.presets import Pose
from tron2_pose_studio.station.link import Frame, MobileStillness, SLOW_RAD_S


class MobileFeedbackTests(TestCase):
    def setUp(self):
        self.tracker = MobileStillness()
        self.previous = None

    def sample(self, i, *, axis=4, q=None, dq=None):
        angle = [0.0] * 16
        angle[axis] = (i % 3 - 1) * 0.0001 if q is None else q
        speed = [0.0] * 16
        speed[axis] = (-0.06, 0.01, 0.0, 0.07, -0.04)[i % 5] if dq is None else dq
        return Frame(
            Pose(tuple(angle), (0.0, 0.0)),
            (i * 0.028, i * 0.028 + 0.002),
            monotonic(),
            (2, 8, 7),
            True,
            max(map(abs, speed)) < SLOW_RAD_S,
            velocity_reported=True,
            dq_rad_s=tuple(speed),
        )

    def push(self, f):
        stable = self.tracker.update(f, self.previous)
        self.previous = f
        return stable

    def test_reversing_velocity_with_quiet_encoders(self):
        frames = [self.sample(i) for i in range(120)]
        for a, b in zip(frames, frames[1:]):
            if not a.slow or not b.slow:
                self.assertFalse(b.still(a))  # fixed robot retains strict pair checks
        results = [self.push(f) for f in frames]
        self.assertFalse(any(results[:9]))
        self.assertTrue(all(results[9:]))
        self.assertEqual(frames[3].dq_rad_s[4], 0.07)

    def test_same_direction_large_speed_or_encoder_drift(self):
        for samples in (
            [self.sample(i, dq=0.06) for i in range(60)],
            [self.sample(i, dq=(-1) ** i * 0.3) for i in range(60)],
            [self.sample(i, q=i * 0.0002) for i in range(60)],
            [self.sample(i, q=i * 0.001, dq=0.0) for i in range(60)],
        ):
            self.setUp()
            self.assertFalse(any(self.push(f) for f in samples))

    def test_step_or_timing_fault_revokes_immediately(self):
        f = self.sample(16)
        for bad in (
            self.sample(16, q=0.0015),
            self.sample(16, axis=7, dq=0.04),
            self.sample(16, dq=0.5),
            replace(f, when=f.when - 1.5),
            replace(f, identified=False),
            replace(f, stamps=self.sample(15).stamps),
            replace(f, version=(2, 8, 8)),
            replace(f, dq_rad_s=None, slow=False),
            replace(f, pose=replace(f.pose, claws=(20.0, 0.0))),
        ):
            self.setUp()
            for i in range(16):
                stable = self.push(self.sample(i))
            self.assertTrue(stable)
            self.assertFalse(self.push(bad))

    def test_new_connection_does_not_reuse_samples(self):
        for i in range(16):
            stable = self.push(self.sample(i))
        self.assertTrue(stable)
        self.previous = None
        self.assertFalse(self.push(self.sample(0)))
        self.assertFalse(self.push(self.sample(1)))

    def test_omitted_velocity_uses_normal_pair_checks(self):
        for i in range(2):
            f = replace(self.sample(i), dq_rad_s=None, velocity_reported=False, slow=True)
            self.assertEqual(self.push(f), i == 1)
