"""Model selection tests use only fake controller replies."""
import json
import sys
from contextlib import redirect_stderr
from io import BytesIO, StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from tron2_pose_studio import cli

A = "DACH_TRON2A_EXAMPLE"
B = "DACH_TRON2B_EXAMPLE"
HOST = ["--robot-host", "controller.invalid"]


class RobotSelection(TestCase):
    def options(self, *flags):
        with patch.object(sys, "argv", ["tron2-gui", *flags]), patch.object(cli, "main", cli.parse_options):
            return cli.studio_main()

    def reject(self, *flags):
        with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
            self.options(*flags)

    @patch("tron2_pose_studio.robot.urllib.request.build_opener")
    def test_one_read_and_disconnected_start(self, factory):
        for sn in (A, B):
            with self.subTest(sn=sn):
                request = factory.return_value.open
                request.reset_mock()
                request.return_value = BytesIO(json.dumps({"sn": sn}).encode())
                args = self.options("--detect", *HOST)
                request.assert_called_once_with("http://controller.invalid:8888/get_robot_info", timeout=2)
                self.assertEqual(args.robot_id, sn)
                self.assertEqual(args.mobile, sn == B)
                self.assertTrue(args.studio_sources and args.read_only)
                self.assertFalse(args.connect or args.enable_mobile or args.enable_motion or args.offline)

    @patch("tron2_pose_studio.robot.controller_info")
    def test_manual_and_offline_skip_lookup(self, info):
        self.assertFalse(self.options().mobile)
        self.assertTrue(self.options("--mobile").mobile)
        for sn in (A, B):
            args = self.options("--read-only", "--studio-sources", *HOST, "--robot-id", sn)
            self.assertEqual(args.mobile, sn == B)
            self.assertFalse(args.connect or args.enable_mobile)
        for flags in ([], ["--offline", *HOST], ["--fetch-model", *HOST], ["--robot-host", "user@host"]):
            self.reject("--detect", *flags)
        self.reject("--enable-mobile", *HOST, "--robot-id", A)
        info.assert_not_called()

    def test_preview_pitch_is_local_to_the_borrowing_profile(self):
        with TemporaryDirectory() as directory:
            settings = Path(directory) / "robots.json"
            flags = ["--profiles", str(settings), "--read-only", *HOST, "--robot-id"]
            rows = {
                A: {"bundle": "arm.json", "calibration_root": ".", "camera_host": "cam"},
                B: {"camera_host": "cam", "preview_mounts_from": A, "preview_right_pitch_deg": 12.5},
            }
            settings.write_text(json.dumps(rows))
            self.assertEqual(self.options(*flags, B).preview_right_pitch_deg, 12.5)
            self.assertEqual(self.options(*flags, A).preview_right_pitch_deg, 0)
            for value in (True, "12.5", float("nan")):
                rows[B]["preview_right_pitch_deg"] = value
                settings.write_text(json.dumps(rows))
                self.reject(*flags, B)

    @patch("tron2_pose_studio.robot.controller_info")
    def test_rejects_unrecognized_or_changed_identity(self, info):
        for data in ({}, {"sn": "DACH_TRON2C_OTHER"}, {"sn": None}, {"sn": B + "/path"}):
            info.return_value = data
            self.reject("--detect", *HOST)
        info.return_value = {"sn": A}
        for flags in (["--robot-id", B], ["--mobile"], ["--enable-mobile"], ["--enable-motion"]):
            self.reject("--detect", *HOST, *flags)
        info.side_effect = TimeoutError
        self.reject("--detect", *HOST)

    @patch("tron2_pose_studio.robot.controller_info")
    def test_profile_isolation_and_permissions(self, info):
        with TemporaryDirectory() as directory:
            settings = Path(directory) / "robots.json"
            profile = ["--profiles", str(settings), "--detect", *HOST]
            settings.write_text(json.dumps({A: {"bundle": "arm.json", "calibration_root": ".",
                                                "camera_host": "camera"}, B: {}}))
            info.return_value = {"sn": A}
            a = self.options(*profile, "--enable-motion")
            self.assertEqual(a.bundle, Path("arm.json"))
            self.assertFalse(a.mobile or a.enable_mobile or a.connect)
            info.return_value = {"sn": B}
            b = self.options(*profile, "--enable-motion")
            self.assertTrue(b.mobile and b.enable_mobile and b.enable_motion)
            self.assertFalse(b.bundle or b.camera_host or b.calibration_root or b.connect)
            self.assertNotEqual(a.preset_file, b.preset_file)
            self.assertFalse(self.options(*profile).enable_motion)
            for settings_data in ({A: {}}, {B: {"enable_motion": True}}, {B: {"robot_host": "other"}}):
                settings.write_text(json.dumps(settings_data))
                self.reject(*profile)

    def test_remote_fixed_scanner_cannot_replace_mobile_geometry(self):
        from types import SimpleNamespace
        from tron2_pose_studio.station import curobo

        with patch.dict("os.environ", TRON2_CUROBO_HOST="test.invalid"):
            task = SimpleNamespace(limits=curobo.CURRENT, scene=SimpleNamespace(retraction_mm=None))
            self.assertTrue(curobo.enabled(task))
            task.scene.retraction_mm = 0
            self.assertFalse(curobo.enabled(task))
