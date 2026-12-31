"""Resolve a workspace before loading any geometry or opening the SDK."""

import json
import math
import re
import urllib.request
from http.client import HTTPException
from pathlib import Path

DEVICE = re.compile(r"DACH_TRON2([AB])_[A-Za-z0-9_-]+")
HOST = re.compile(r"[a-zA-Z0-9][a-zA-Z0-9.-]*")


class _Direct(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def controller_info(args):
    """Read the identity from the selected host only, independently of the SDK."""
    if not HOST.fullmatch(args.robot_host or ""):
        raise ValueError("Expected a controller hostname or IPv4 address")
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), _Direct())
    try:
        with opener.open(f"http://{args.robot_host}:8888/get_robot_info", timeout=2) as response:
            raw = response.read(65537)
            if len(raw) > 65536:
                raise ValueError("Controller info too large")
            data = json.loads(raw)
    except HTTPException as exc:
        raise OSError("Incomplete controller response") from exc
    if not isinstance(data, dict):
        raise ValueError("Invalid controller info")
    return data


def select_robot(args):
    """An explicit lookup or full ID selects geometry, never grants motion."""
    if args.detect:
        if not args.studio or args.offline or args.fetch_model or not args.robot_host:
            raise ValueError("--detect requires a hardware workspace with --robot-host")
        if not HOST.fullmatch(args.robot_host):
            raise ValueError("Invalid --robot-host")
        try:
            sn = controller_info(args).get("sn")
        except (OSError, ValueError) as exc:
            raise ValueError("无法读取设备编号 / Detection failed. Check host or replace --detect with --robot-id.") from exc
        if not isinstance(sn, str) or not DEVICE.fullmatch(sn):
            raise ValueError("未知设备 / Expected a full DACH_TRON2A_ or DACH_TRON2B_ software ID")
        if args.robot_id and sn != args.robot_id:
            raise ValueError("设备编号不匹配 / Detected ID differs from --robot-id")
        if (args.mobile or args.enable_mobile) and not sn.startswith("DACH_TRON2B_"):
            raise ValueError("机型不匹配 / Detected A with mobile controls requested")
        args.robot_id = sn
        if not (args.enable_motion or args.enable_mobile):
            args.read_only = True
        args.studio_sources = True

    args.mount_reference = None
    args.preview_right_pitch_deg = 0.0
    if args.profiles:
        if not (args.studio and args.robot_host and (args.enable_motion or args.enable_mobile or args.read_only)
                and DEVICE.fullmatch(args.robot_id or "")):
            raise ValueError("--profiles needs a controller and --detect or a full --robot-id in hardware mode")
        settings = json.loads(args.profiles.expanduser().read_text(encoding="utf-8"))
        row = settings.get(args.robot_id) if isinstance(settings, dict) else None
        if not isinstance(row, dict):
            raise ValueError("没有匹配的设备配置 / No matching device in --profiles")
        # Only trusted local calibration and preview settings. Never import transport
        # identity, permissions or connection commands from a profile.
        for key, value in row.items():
            if key == "preview_right_pitch_deg":
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError("Right wrist preview pitch must be a finite number in degrees")
                args.preview_right_pitch_deg = value
                continue
            if key == "preview_mounts_from":
                if (not args.robot_id.startswith("DACH_TRON2B_") or not isinstance(value, str)
                        or not DEVICE.fullmatch(value) or not value.startswith("DACH_TRON2A_")):
                    raise ValueError("Mount preview needs a fixed-arm reference for a mobile robot")
                reference = settings.get(value)
                if not isinstance(reference, dict) or not all(
                    isinstance(reference.get(k), str) and reference[k] for k in ("bundle", "calibration_root")
                ):
                    raise ValueError("Mount reference requires a calibrated profile")
                args.mount_reference = (value, reference["bundle"], reference["calibration_root"])
                continue
            if key not in ("bundle", "calibration_root", "camera_host", "planner_exec"):
                raise ValueError(f"Unsupported profile option: {key}")
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f"Invalid profile value: {key}")
            if getattr(args, key) is not None:
                raise ValueError(f"Duplicate option in command and profile: {key}")
            setattr(args, key, value if key == "camera_host" else Path(value).expanduser())
        if "preview_right_pitch_deg" in row and not args.mount_reference:
            raise ValueError("Right wrist preview pitch requires preview_mounts_from")
        if args.mount_reference and (args.bundle or not args.camera_host):
            raise ValueError("Mount preview requires live cameras without a local bundle")
        args.studio_sources = True

    if args.enable_mobile and (args.robot_id or "").startswith("DACH_TRON2A_"):
        raise ValueError("A 型不支持底盘控制 / Platform control requires a mobile B controller")
    if args.studio and (args.robot_id or "").startswith("DACH_TRON2B_"):
        args.mobile = True
    args.mobile = args.mobile or args.enable_mobile
