"""Offline checks for the mobile B station and its shared SDK connection."""

from dataclasses import replace
from threading import Event
from time import monotonic
from unittest import TestCase, skipUnless
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from tron2_pose_studio import assets, cli
from tron2_pose_studio.client import Tron2OfficialClient
from tron2_pose_studio.presets import Pose
from tron2_pose_studio.reach.limits import CURRENT
from tron2_pose_studio.reach.world import SLICES, Scene, Task, World
from tron2_pose_studio.station.app import Station
from tron2_pose_studio.station.dual import PairWorld
from tron2_pose_studio.station.link import CombinedClient
from tron2_pose_studio.station.mobile import BASE, DRIVE, POSITION, VELOCITY, MobileControl, mount_retraction
from tron2_pose_studio.station.web_motion import MobileTrialClient, PathJob

ID = "DACH_TRON2B_TEST"
OPTIONS = ["--studio", "--mobile", "--enable-motion", "--robot-host", "robot.invalid", "--robot-id", ID]
CACHE = assets.CACHE.parent / assets.MOBILE_COMMIT


class CombinedStation(TestCase):
    def test_explicit_opt_in(self):
        args = cli.parse_options(OPTIONS)
        self.assertTrue(args.enable_mobile and args.enable_motion)
        self.assertFalse(args.read_only or args.connect or args.bundle)

    def test_separate_command_channels(self):
        link = CombinedClient("robot.invalid", 5000, ID)
        with patch.object(Tron2OfficialClient, "_send_request") as send:
            for title in (DRIVE, POSITION, VELOCITY, "request_moveh", "request_set_limx_2fclaw_cmd"):
                link._send_request(title, {}, "guid")
            for title in ("request_movej", "request_servoj", "request_robot_action"):
                with self.assertRaises(RuntimeError):
                    link._send_request(title, {}, "guid")
            self.assertEqual(send.call_count, 5)

    def test_silent_lift_does_not_block_arm_feedback_or_ownership(self):
        live = Mock()
        live.snapshot.return_value = {"base": {"status": "ok", "vx": 0, "wz": 0}, "lift": {"status": "empty"}}
        control = MobileControl(Mock(), live, lambda: True, Event())
        self.assertFalse(control.arm_ready())
        control.mode, control.checked = "dev", monotonic()
        self.assertTrue(control.arm_ready())
        for attr, value in (
            ("held", {"x": 0.1}),
            ("pending", 1),
            ("zero_requested", True),
            ("lifting", True),
            ("driving", True),
        ):
            with patch.object(control, attr, value):
                self.assertFalse(control.arm_ready())
        control.cancel_input()
        self.assertTrue(control.arm_ready())
        self.assertIsNone(mount_retraction(live.snapshot.return_value))
        self.assertEqual(mount_retraction({"lift": {"status": "ok", "mm": 500, "travel": 610}}), 110)

    def test_recheck_identity_after_handoff(self):
        client = MobileTrialClient("robot.invalid", 5000, ID)
        with patch.object(Tron2OfficialClient, "request", return_value={"accid": "another"}):
            with self.assertRaisesRegex(ValueError, "controller ID"):
                client.request(BASE, {})

    def test_first_edit_uses_measured_arm(self):
        app = Mock(mount=object(), robot_editor=True, side="left", result={"free": [[0.0] * 7]}, index=0)
        app.arm_start.return_value = np.arange(7)
        app.target.manual_joints.return_value = None
        q, source = Station.arm_goal(app)
        self.assertEqual(source, "start")
        np.testing.assert_array_equal(q, np.arange(7))
        app.target.manual_joints.return_value = q + 0.1
        edited, source = Station.arm_goal(app)
        self.assertEqual(source, "joint")
        np.testing.assert_array_equal(edited, q + 0.1)


@skipUnless(
    (CACHE / "DAM_TRON2B/xml/robot.xml").exists() and (CACHE / "DACH_TRON2B/xml/robot_grasper.xml").exists(),
    "Run tron2-gui --mobile --fetch-model first",
)
class MobileModel(TestCase):
    @classmethod
    def setUpClass(cls):
        args = cli.parse_options(OPTIONS)
        with patch.object(assets, "urlopen", side_effect=AssertionError("offline")):
            cal, *_ = cli._model_files(args)
        cls.scene = replace(Scene.load(args.collision_xml, cal), table_enabled=False, retraction_mm=110)
        cls.pose = Pose(cls.scene.start, cls.scene.openings)

    def test_lift_collision_geometry(self):
        for mm in (0, 290, 610):
            world = PairWorld(Task(replace(self.scene, retraction_mm=mm), limits=CURRENT))
            self.assertTrue(world.valid(world.task.start), world.failure)
            self.assertAlmostEqual(world.m.body("lift_stand_Link").pos[2], -0.99125 + mm / 1000)
            self.assertAlmostEqual(world.m.body("base_Link").pos[2], 1.2666 - mm / 1000)
            self.assertEqual(world.m.nq, 34)

    def test_movej_preserves_unedited_joints(self):
        for side, indices in (("left", [0]), ("right", [7]), ("both", [1, 7])):
            goal = np.array(self.pose.q[:14])
            goal[indices] += np.deg2rad(1)
            selection = goal if side == "both" else goal[SLICES[side]]
            plan = dict(
                schema="tron2.joints.v1",
                side=side,
                q=self.pose.q,
                waypoints=[selection.tolist()],
                include_table=False,
            )
            job = PathJob(plan, self.scene, 0.4)
            np.testing.assert_array_equal(job.direct_target(self.pose), goal)

    def test_cartesian_feedback_mismatch(self):
        client = MobileTrialClient("robot.invalid", 5000, ID)
        tcp = Mock()
        for side in SLICES:
            w = World(Task(self.scene, side, offset=0, limits=CURRENT), include_table=False)
            pos, rot = w.fk(self.pose.q[SLICES[side]])
            setattr(tcp, side + "_pos", np.array(pos))
            setattr(tcp, side + "_quat", Rotation.from_matrix(rot).as_quat(scalar_first=True))
        with patch.object(client, "get_move_pose", return_value=tcp):
            client.check_cartesian(self.scene, self.pose, "both")
            tcp.right_pos[0] += 0.6
            client.check_cartesian(self.scene, self.pose, "left")
            with self.assertRaisesRegex(ValueError, "right TCP mismatch"):
                client.check_cartesian(self.scene, self.pose, "both")
