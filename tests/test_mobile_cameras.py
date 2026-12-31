"""Offline B camera integration. No SDK or SSH connection is opened."""

from types import SimpleNamespace
from unittest import TestCase, skipUnless

import numpy as np

from tron2_pose_studio import assets, cli
from tron2_pose_studio.client import PROTOCOL_JOINT_NAMES
from tron2_pose_studio.reach.world import Scene
from tron2_pose_studio.station.rgbd import capture_pose, decode

OPTIONS = [
    "--studio", "--read-only", "--robot-host", "robot.invalid",
    "--robot-id", "DACH_TRON2B_TEST", "--camera-host", "guest@camera.invalid",
]
CACHE = assets.CACHE.parent / assets.MOBILE_COMMIT


class MobileCameras(TestCase):
    def test_camera_does_not_grant_control(self):
        args = cli.parse_options(OPTIONS)
        self.assertTrue(args.mobile and args.studio_sources and args.read_only)
        self.assertFalse(args.enable_motion or args.enable_mobile or args.bundle)

    @skipUnless((CACHE / "DACH_TRON2B/urdf/robot_grasper.urdf").exists(), "B model not installed")
    def test_mobile_live_intrinsics_and_named_joints(self):
        import cv2

        args = cli.parse_options(OPTIONS)
        rig, assembly, vendor, _ = cli._model_files(args)
        self.assertEqual(assembly, vendor)
        custom = SimpleNamespace(provenance={"urdf": {"path": "camera-only.urdf"}})
        scene = Scene.load(args.collision_xml, custom, planning_urdf=args.planning_urdf)
        self.assertEqual(scene.urdf, str(vendor))
        plain = SimpleNamespace(provenance=rig.provenance)
        self.assertEqual(Scene.load(args.collision_xml, plain), Scene.load(args.collision_xml, rig))
        joints = dict.fromkeys(
            (ros for cam in rig.cameras.values() for ros, _ in cam.ros_to_urdf), 0.
        )
        np.testing.assert_allclose(rig.pose_cv("head", joints)[:3, 2], [1, 0, 0], atol=1e-7)
        joints.update(abad_L_Joint=.3, knee_R_Joint=-1., head_pitch_Joint=.6)
        q = dict(zip(PROTOCOL_JOINT_NAMES, capture_pose(rig, joints), strict=True))
        self.assertEqual(q["proximal_pitch_L_Joint"], .3)
        self.assertEqual(q["elbow_R_Joint"], -1.)
        self.assertLess(rig.pose_cv("head", joints)[2, 2], -.5)
        jpeg = cv2.imencode(".jpg", np.zeros((24, 32, 3), np.uint8))[1].tobytes()
        for name, pose in rig.camera_poses(q).items():
            meta = dict(name=name, joints=joints, t=1, size=[64, 48], color_k=[40,0,30,0,42,22,0,0,1])
            view, _ = decode(rig, (meta, jpeg, b""))
            np.testing.assert_allclose(view.transform, pose, atol=1e-7)
            np.testing.assert_allclose(view.frame.matrix, [[20,0,15], [0,21,11], [0,0,1]])

    @skipUnless((CACHE / "DACH_TRON2B/urdf/robot_grasper.urdf").exists(), "B model not installed")
    def test_reference_is_visual_only_and_switches_without_drift(self):
        from dataclasses import replace
        from unittest.mock import Mock
        from tron2_pose_studio.station.vision import View, Vision

        args = cli.parse_options(OPTIONS)
        rig, _, _, _ = cli._model_files(args)
        scene = Scene.load(args.collision_xml, rig)
        source = "DACH_TRON2A_OTHER"
        flip = np.diag([-1., -1., 1., 1.])
        left = rig.cameras["left_wrist"]
        ref = SimpleNamespace(provenance={"robot_accid": source}, cameras={
            **rig.cameras, "left_wrist": replace(left, mount_cv=left.mount_cv @ flip)
        })
        with self.assertRaises(ValueError):
            rig.add_reference("DACH_TRON2A_WRONG", ref)
        rig.add_reference(source, ref)
        self.assertEqual(scene, Scene.load(args.collision_xml, rig))
        v = Vision(args, rig, Mock(), Mock())
        v.remember = v.draw = Mock()
        v.real_cloud = True
        v.packet = {"images": {}}
        v._sensor_views = {"left_wrist": View(None, left.mount_cv)}
        v._project_live({})
        self.assertEqual(v.mount_mode, "left180")
        np.testing.assert_allclose(v.views["left_wrist"].transform, left.mount_cv, atol=1e-10)
        for mode in ("reference", "left180", "nominal", "reference", "nominal"):
            v.depth_frames.append("old")
            v.action("mounts", mode)
            self.assertFalse(v.depth_frames)
            expected = left.mount_cv @ flip if mode == "reference" else left.mount_cv
            np.testing.assert_allclose(v.views["left_wrist"].transform, expected, atol=1e-10)

        from scipy.spatial.transform import Rotation

        right = rig.cameras["right_wrist"].mount_cv
        rig.add_reference(source, ref, right_pitch_deg=12.5)
        adjusted = Vision(args, rig, Mock(), Mock())
        self.assertEqual(adjusted.mount_mode, "adjusted")
        self.assertEqual(scene, Scene.load(args.collision_xml, rig))
        original = rig.preview_offsets["left180"]
        offsets = rig.preview_offsets["adjusted"]
        for key in ("head", "left_wrist"):
            np.testing.assert_array_equal(offsets[key], original[key])
        np.testing.assert_allclose(original["right_wrist"], np.eye(4), atol=1e-10)
        predicted = right @ offsets["right_wrist"]
        np.testing.assert_allclose(predicted[:3, 3], right[:3, 3], atol=1e-10)
        expected_rotation = right[:3, :3] @ Rotation.from_euler("x", 12.5, degrees=True).as_matrix()
        np.testing.assert_allclose(predicted[:3, :3], expected_rotation, atol=1e-10)

    @skipUnless((CACHE / "DACH_TRON2B/urdf/robot_grasper.urdf").exists()
                and all((assets.CACHE / name).exists() for name in assets.WRIST_CAD),
                "Run tron2-gui --mobile --fetch-model first")
    def test_mobile_wrist_meshes_match_the_fixed_arm_on_both_layers(self):
        from unittest.mock import Mock, patch
        from tron2_pose_studio.reach.view import attachments

        args = cli.parse_options(OPTIONS)
        rig, *_ = cli._model_files(args)
        scene = Scene.load(args.collision_xml, rig)
        api = Mock()
        with patch("tron2_pose_studio.reach.view._viser_name_from_frame",
                   side_effect=lambda graph, link, root: f"{root}/{link}"):
            attachments(api, scene, Mock(), False)
        calls = api.add_mesh_simple.call_args_list
        self.assertEqual(len(calls), 8)
        for call in calls:
            name, vertices, faces = call.args
            self.assertGreater(len(faces), 500, name)
            self.assertGreater(vertices[:, 0].max(), .09, name)
        for side in "LR":
            link = f"wrist_roll_{side}_Link"
            self.assertEqual(assets.wrist_cad(args.collision_xml.parent.parent, link),
                             assets.wrist_cad(assets.CACHE, link))
