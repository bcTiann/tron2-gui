"""Tron2 GUI · Local TRON2 workspace and teach pendant."""

import argparse
import os
import re
import signal
import sys
from pathlib import Path
from threading import Event

from . import assets
from .robot import DEVICE, HOST, select_robot
from .station import ISAAC_TASKS

SIDES = ("left", "right")


def load_visual_urdf(assembly: Path, vendor: Path, *, reach=False, mobile=None):
    """Use measured joint frames, filling missing body meshes and fitting the OEM claws."""
    import xml.etree.ElementTree as ET
    from copy import deepcopy
    from io import BytesIO

    import yourdfpy

    def branch(tree, mount):
        joints = tree.findall("joint")
        root = tree.find(f"joint[@name='{mount}']")
        if root is None:
            raise ValueError(f"URDF 缺少安装关节 {mount}")
        selected = {root}
        links = {root.find("child").attrib["link"]}
        for _ in joints:
            downstream = {joint for joint in joints if joint.find("parent").attrib["link"] in links}
            if downstream <= selected:
                break
            selected.update(downstream)
            links.update(joint.find("child").attrib["link"] for joint in downstream)
        return [
            node for node in tree if node in selected or (node.tag == "link" and node.get("name") in links)
        ]

    assembly, vendor = assembly.resolve(strict=True), vendor.resolve(strict=True)
    model, native = ET.parse(assembly).getroot(), ET.parse(vendor).getroot()
    world_to_base = model.find("joint[@name='world_to_base']")
    if world_to_base is not None:
        model.remove(world_to_base)
        model.remove(model.find("link[@name='world']"))
    if mobile and assembly == vendor:
        # DAM has the moving platform, B arms and a one-piece gripper. Keep
        # the Studio articulated fingers on the matching wrist mount.
        model = ET.parse(mobile / "urdf/robot.urdf").getroot()
        for name in ("lift_platform_Joint", "grasper_L_Joint", "grasper_R_Joint"):
            for part in branch(model, name):
                model.remove(part)
        for letter in "LR":
            for part in branch(native, f"grasper_base_{letter}_Joint"):
                model.append(deepcopy(part))
    elif mobile and model.find("joint[@name='base_2_Joint']") is not None:
        for part in branch(model, "base_2_Joint"):
            model.remove(part)
    for side in SIDES if assembly != vendor else ():
        for part in branch(model, f"{side}_adapter_mount"):
            model.remove(part)
        for part in branch(native, f"grasper_base_{side[0].upper()}_Joint"):
            model.append(deepcopy(part))

    assets = vendor.parent.parent / "meshes"
    for link in model.findall("link"):
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            name = Path(mesh.attrib["filename"])
            if reach and name.name.startswith("wrist_roll_") and name.name.endswith("_Link_cam.STL"):
                name = Path(name.name.replace("_cam.STL", ".STL"))
            if (
                reach
                and name.parts[:2] in {("meshes", "cameras"), ("meshes", "wrist_camera_brackets")}
                and "wrist" in link.get("name", "")
            ):
                link.remove(visual)
                continue
            local, fallback = assembly.parent / name, assets / name.name
            if mobile and assembly == vendor and "DAM_TRON2B" in name.parts:
                mesh.set("filename", str(mobile / "meshes" / name.name))
            elif assembly != vendor and local.is_file():
                mesh.set("filename", str(local))
            elif fallback.is_file():
                mesh.set("filename", str(fallback))
            elif name.parts[:2] in {("meshes", "cameras"), ("meshes", "wrist_camera_brackets")}:
                link.remove(visual)  # Retain the calibrated camera and optical frames.
            else:
                raise FileNotFoundError(f"{link.get('name')} 缺少网格：{name}")
    return yourdfpy.URDF.load(
        BytesIO(ET.tostring(model, encoding="utf-8")),
        filename_handler=yourdfpy.filename_handler_null,
        load_collision_meshes=False,
        build_collision_scene_graph=False,
    )


def parse_options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument(
        "--read-only", action="store_true", help="Read feedback only, including chassis and lift with --mobile"
    )
    modes.add_argument("--enable-motion", action="store_true", help="Enable confirmed hardware motion")
    modes.add_argument("--offline", action="store_true", help="Inspect targets without an SDK connection")
    modes.add_argument(
        "--fetch-model", action="store_true", help="Download, verify and cache the model, then exit"
    )
    parser.add_argument(
        "--reach",
        action="store_true",
        help="Reach and Plan workspace (requires --offline or explicit --read-only)",
    )
    parser.add_argument(
        "--reach-snapshot", type=Path, help="Replay a local controller feedback record in offline Reach"
    )
    parser.add_argument("--studio", action="store_true", help="Tron2 GUI workspace and teach pendant")
    parser.add_argument(
        "--presets-without-table",
        action="store_true",
        help="Table-free test rig: omit the virtual table for fixed arm presets only",
    )
    vision = parser.add_mutually_exclusive_group()
    vision.add_argument("--rgbd-snapshot", type=Path, help="Calibrated Cap-X snapshot for offline Tron2 GUI")
    vision.add_argument("--rgbd-profile", type=Path, help="Cap-X read-only ROS camera profile for Tron2 GUI")
    vision.add_argument("--isaac-host", help="SSH host for the isolated RoboDojo simulation")
    parser.add_argument("--isaac-root", help="Absolute RoboDojo-TRON2 path on the SSH host")
    parser.add_argument(
        "--isaac-task", choices=ISAAC_TASKS, help="RoboDojo scene for Isaac Lab (default: stack_blocks)"
    )
    parser.add_argument("--reach-cache", type=Path, default=Path("output/reach"))
    parser.add_argument("--port", type=int, default=8767, help="Local UI port")
    parser.add_argument("--detect", action="store_true",
                        help="Read the controller ID once via HTTP and choose A/B (defaults to read-only)")
    parser.add_argument("--profiles", type=Path, help="Trusted local JSON settings keyed by full software ID")
    parser.add_argument("--robot-host", help="TRON2 controller IPv4 address or hostname")
    parser.add_argument("--robot-port", type=int, default=5000, help="Controller SDK WebSocket port")
    parser.add_argument("--robot-id", help="Your controller's DACH_TRON2A_... or mobile DACH_TRON2B_... accid")
    parser.add_argument("--model-dir", type=Path, help="Existing verified DACH_TRON2A directory")
    parser.add_argument(
        "--calibration-root", type=Path, help="Directory containing sp_vision/configs calibration data"
    )
    parser.add_argument("--bundle", type=Path, help="Matching calibration_bundle.json")
    parser.add_argument("--camera-host", help="SSH [user@]host for synchronized ROS 2 head capture")
    parser.add_argument("--initial-preview", type=Path, help="Single pose JSON with robot_accid")
    parser.add_argument("--preset-file", type=Path, help="Override the per-device preset file")
    parser.add_argument(
        "--idle-timeout", type=int, default=1800, metavar="SECONDS",
        help="Stop an unattended workspace after 1800s (0 keeps it running)",
    )
    parser.add_argument("--no-browser", action="store_true", help="Print URL without opening a browser")
    parser.add_argument(
        "--studio-sources",
        action="store_true",
        help="Switchable sources. Starts disconnected. Only --detect queries controller info at launch.",
    )
    parser.add_argument("--planner-exec", type=Path, help="Local offline MoveP / MoveL planner executable")
    parser.add_argument("--planner-host", help="Optional SSH host for offline MoveP / MoveL")
    parser.add_argument("--planner-root", help="Absolute RoboDojo root for the offline planner")
    parser.add_argument("--mobile", action="store_true", help="Mobile dual-arm chassis and lift")
    modes.add_argument("--enable-mobile", action="store_true",
                       help="Enable High Level Dev chassis and lift controls only (arms remain read-only)")
    args = parser.parse_args(argv)
    try:
        select_robot(args)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if args.mobile and not args.fetch_model:
        if not args.studio or args.isaac_host or args.reach_snapshot:
            parser.error("Mobile mode uses Studio without Isaac or replay sources")
        if args.enable_motion:
            if not args.robot_host or not re.fullmatch(r"DACH_TRON2B_[A-Za-z0-9_-]+", args.robot_id or ""):
                parser.error("Combined control needs --robot-host and the full DACH_TRON2B_... controller ID")
            if args.model_dir:
                parser.error("Use the pinned TRON2B model for combined control")
            args.enable_mobile = True
        args.studio_sources = True
        if args.enable_mobile:
            if not args.robot_host or not args.robot_id:
                parser.error("--enable-mobile requires explicit --robot-host and --robot-id")
            # Only explicit full control opts into the arm transport.
            args.read_only = not args.enable_motion

    if not 0 <= args.idle_timeout <= 2_147_483_647:
        parser.error("--idle-timeout must be 0 to 2147483647 seconds")
    if args.planner_exec:
        args.planner_exec = args.planner_exec.expanduser().resolve()
        if (not args.studio or args.planner_host or args.planner_root or args.isaac_host
                or not args.planner_exec.is_file() or not os.access(args.planner_exec, os.X_OK)):
            parser.error("Use --studio with a local --planner-exec or an SSH planner, not both")
    if (args.planner_host or args.planner_root) and not (
        args.studio and args.planner_host and args.planner_root
        and re.fullmatch(r"(?:[\w.]+@)?[\w][\w.-]*", args.planner_host)
        and args.planner_root.startswith("/")
    ):
        parser.error("Use --studio with --planner-host and absolute --planner-root together")
    if args.studio_sources:
        if not args.studio or args.rgbd_profile or args.rgbd_snapshot:
            parser.error("--studio-sources requires Tron2 GUI without a replay or live profile")
        if args.robot_host or args.camera_host:
            if not (args.robot_host and args.robot_id and (args.enable_motion or args.read_only)):
                parser.error("Robot source requires host, ID and explicit SDK mode")
        elif not args.offline:
            parser.error("Use --offline without a robot source")
    if any(x is not None for x in (args.isaac_host, args.isaac_root, args.isaac_task)):
        args.isaac_task = args.isaac_task or "stack_blocks"
        virtual = args.offline and not any((args.robot_host, args.camera_host, args.bundle, args.calibration_root))
        if not (
            args.isaac_host
            and args.isaac_root
            and args.studio
            and (args.studio_sources or (args.offline and not args.robot_host))
            and not args.reach_snapshot
            and (virtual or (args.bundle and args.calibration_root and args.robot_id))
            and args.isaac_root.startswith("/")
            and re.fullmatch(r"(?:[\w.]+@)?[\w][\w.-]*", args.isaac_host)
        ):
            parser.error(
                "Isaac needs --studio, --offline or --studio-sources, SSH host, absolute root. "
                "For hardware or custom calibration provide ID, bundle and calibration root."
            )
        try:
            import cv2  # noqa: F401
        except ImportError:
            parser.error("Isaac requires --extra camera")
    if (args.rgbd_snapshot or args.rgbd_profile) and (
        not args.studio
        or not args.bundle
        or (args.rgbd_snapshot and not args.offline)
        or (args.rgbd_profile and not args.read_only)
    ):
        parser.error(
            "RGB-D requires calibrated --studio with --offline for recordings or --read-only for streams"
        )
    if args.studio:
        if args.initial_preview or (args.camera_host and not args.studio_sources) or args.fetch_model:
            parser.error("--studio does not accept preview files, camera hosts or model downloads")
        if not args.offline and not (
            (args.read_only or args.enable_motion) and args.robot_host and args.robot_id
        ):
            parser.error("--studio requires --offline or explicit mode, controller host and ID")
        if args.enable_motion and not (args.bundle or args.mobile):
            parser.error("Tron2 GUI motion requires matching local calibration")
        args.reach = True
    if (
        args.reach
        and not args.offline
        and not args.studio
        and not (args.read_only and args.robot_host and args.robot_id and not args.camera_host)
    ):
        parser.error("--reach requires --offline, or --read-only with explicit --robot-host and --robot-id")
    if args.reach_snapshot and not (args.reach and args.offline and args.robot_id):
        parser.error("--reach-snapshot requires --reach --offline --robot-id")
    args.record = None
    if args.reach_snapshot:
        from .reach.feedback import load_snapshot

        try:
            args.record = load_snapshot(args.reach_snapshot, args.robot_id)
        except (OSError, ValueError, TypeError, RuntimeError) as exc:
            parser.error(f"Invalid feedback snapshot: {exc}")
    if not 1 <= args.port <= 65535 or not 1 <= args.robot_port <= 65535:
        parser.error("Ports must be in 1..65535.")
    if args.fetch_model:
        if args.model_dir:
            parser.error("--fetch-model installs to the default cache. Use --model-dir for existing models.")
        return args
    args.read_only = not args.enable_motion
    args.connect = not args.offline and not args.reach
    if args.offline:
        if args.camera_host or args.robot_host:
            parser.error("--offline cannot use a hardware host.")
        args.robot_id = args.robot_id or "offline"
    else:
        args.robot_host = args.robot_host or os.environ.get("TRON2_ROBOT_HOST")
        args.robot_id = args.robot_id or os.environ.get("TRON2_ROBOT_ID")
        if sys.stdin.isatty():
            args.robot_host = args.robot_host or input("控制器 IP / Controller IP: ").strip()
            args.robot_id = args.robot_id or input("设备编号 / Controller accid (DACH_TRON2A_...): ").strip()
        if not HOST.fullmatch(args.robot_host or ""):
            parser.error("Provide --robot-host with the SDK controller's IP or hostname.")
    if not (args.offline and args.robot_id == "offline"):
        match = DEVICE.fullmatch(args.robot_id or "")
        if not match or (match[1] == "B" and not args.mobile):
            parser.error("Provide the exact controller ID for this workspace.")
    if bool(args.calibration_root) != bool(args.bundle):
        parser.error("Use --calibration-root and --bundle together.")
    nominal = args.mobile and args.robot_id.startswith("DACH_TRON2B_") and args.studio_sources
    if args.camera_host and (
        not (args.bundle or nominal) or not re.fullmatch(r"(?:[\w.]+@)?[\w][\w.-]*", args.camera_host)
    ):
        parser.error("--camera-host needs [user@]host and the device calibration options.")
    default_file = Path.home() / ".config" / "tron2-pose-studio" / f"{args.robot_id}.json"
    args.preset_file = (args.preset_file or default_file).expanduser()
    return args


def _model_files(args):
    from types import SimpleNamespace

    from .calibration import Tron2Calibration

    directory = args.model_dir.expanduser() if args.model_dir else assets.CACHE
    if getattr(args, "mobile", False) and not args.robot_id.startswith("DACH_TRON2A_"):
        vendor, args.collision_xml = assets.mobile_arms()
        # The camera assembly may contain calibrated link offsets. Solve with
        # the arm URDF paired with the collision XML, in the same base frame.
        args.planning_urdf = vendor
        print(f"Verified DACH_TRON2B arm model · {vendor.parent.parent}", flush=True)
    else:
        print(f"Verifying DACH_TRON2A model · {directory}", flush=True)
        vendor, args.collision_xml = assets.full_model(directory, fetch=args.model_dir is None)
    assembly = vendor
    calibration = SimpleNamespace(base_link="base_Link", provenance={"urdf": {"path": str(vendor)}})
    camera = None
    if args.bundle:
        root = args.calibration_root.expanduser().resolve(strict=True)
        calibration = Tron2Calibration(args.bundle, root)
        if calibration.provenance["robot_accid"] != args.robot_id or calibration.base_link != "base_Link":
            raise ValueError("Calibration robot ID or base frame does not match.")
        assembly = Path(calibration.provenance["urdf"]["path"])
        if args.camera_host and not getattr(args, "studio_sources", False):
            camera = root / "sp_vision/configs/head_config.json"
    elif args.camera_host and args.mobile:
        from .mobile_cameras import MobileRig

        calibration = MobileRig(vendor)
        if getattr(args, "mount_reference", None):
            source, bundle, root = args.mount_reference
            calibration.add_reference(
                source, Tron2Calibration(bundle, root), right_pitch_deg=args.preview_right_pitch_deg
            )
            print(f"RGB-D · 借用外参 / Preview mounts from {source} · Live intrinsics", flush=True)
        else:
            print("RGB-D · 实时内参，估算安装外参 / Live intrinsics, nominal mounts", flush=True)
    elif getattr(args, "isaac_host", None) and args.offline:
        from .sim_camera import SimulationRig

        calibration = SimulationRig(vendor)
        print("Isaac Lab · virtual RGB-D cameras · 640×480", flush=True)
    return calibration, assembly, vendor, camera


def models(args):
    calibration, assembly, vendor, camera = _model_files(args)
    return calibration, load_visual_urdf(assembly, vendor, reach=getattr(args, "reach", False)), camera


def studio_main():
    """Launch the workspace offline unless the operator chooses an SDK mode."""
    argv = sys.argv[1:]
    if not any(flag in argv for flag in ("--fetch-model", "--studio")):
        argv = ["--studio", *argv]
    if not any(flag in argv for flag in ("--fetch-model", "--offline", "--read-only", "--enable-motion", "--enable-mobile", "--detect")):
        argv = ["--offline", *argv]
    return main(argv)


def main(argv=None):
    args = parse_options(argv)
    try:
        if getattr(args, "mobile", False):
            args.mount_dir = assets.mobile_model()
            print(f"Verified DAM_TRON2B model · {args.mount_dir}", flush=True)

        if args.fetch_model:
            if args.mobile:
                assets.mobile_arms()
            assets.full_model(assets.CACHE, fetch=True)
            print(f"Verified {assets.CACHE}")
            return
        calibration, assembly, vendor, camera = _model_files(args)
    except (ValueError, OSError, ImportError, KeyError) as exc:
        raise SystemExit(f"TRON2 setup failed: {exc}") from exc

    if not args.studio:
        import viser

        server = viser.ViserServer(host="127.0.0.1", port=args.port, label="Tron2 GUI · Classic")
        try:
            return run_workspace(args, server, calibration, assembly, vendor, camera)
        finally:
            server.stop()

    from .station.boot import workspace_server

    with workspace_server(args.port) as server:
        run_workspace(args, server, calibration, assembly, vendor)


def run_workspace(args, server, calibration, assembly, vendor, camera=None):
    studio = None
    wake = Event()
    stopping = False

    def stop(*_):
        nonlocal stopping
        # uv may forward a signal already delivered to the whole foreground
        # group. Event.set() holds a non-reentrant lock during notification.
        if stopping:
            return
        stopping = True
        wake.set()
        if studio is not None:
            studio.stop.set()

    def announce():
        url = f"http://127.0.0.1:{server.get_port()}/"
        mode = "OFFLINE" if args.offline else "READ ONLY" if args.read_only else "HARDWARE CONTROL"
        if args.enable_mobile:
            mode = "ARMS + CHASSIS + LIFT CONTROL" if args.enable_motion else "CHASSIS + LIFT CONTROL · ARMS READ ONLY"
        print(f"{args.robot_id} · {mode} · {url}", flush=True)
        if not args.no_browser:
            import webbrowser

            webbrowser.open(url)

    try:
        if server.get_port() != args.port:
            raise SystemExit(f"Port {args.port} busy. Set --port to another local port.")
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, stop)
        # Explicit standalone Isaac launches are jobs, even with no browser.
        lazy = args.studio and (args.studio_sources or not args.isaac_host)
        import mujoco as mj

        # Limit the extra mesh compiler cache in this CLI process only.
        cache = mj.mj_getCache()
        mj.mj_setCacheCapacity(cache, min(mj.mj_getCacheCapacity(cache), 64 * 1024**2))
        if lazy:
            from .station.scene import Viewport

            server.scene.set_up_direction("+z")
            Viewport.camera(server.initial_camera, "mobile" if args.mobile else "home", None)
            server.on_client_connect(lambda client: wake.set())
            if args.idle_timeout:
                print(
                    f"无人连接时自动退出 / Idle timeout: {args.idle_timeout}s (--idle-timeout 0 to disable)",
                    flush=True,
                )
            announce()
            if not wake.wait(args.idle_timeout or None) or stopping:
                return
        try:
            urdf = load_visual_urdf(
                assembly, vendor, reach=args.reach, mobile=getattr(args, "mount_dir", None)
            )
        except (ValueError, OSError, ImportError, KeyError) as exc:
            raise SystemExit(f"TRON2 setup failed: {exc}") from exc
        if stopping:
            return
        if args.studio:
            from .station.app import Station

            studio = Station(server, args, calibration, urdf)
        else:
            from .studio import Studio

            studio = Studio(server, args, calibration, urdf, camera)
        if stopping:
            return
        studio.start()
        if not lazy:
            announce()
        studio.stop.wait()
    finally:
        if studio is not None:
            studio.close()


if __name__ == "__main__":
    studio_main()
