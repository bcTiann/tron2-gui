"""TRON2B live RGB-D with nominal mechanical mounts and ROS CameraInfo."""

from dataclasses import dataclass
from threading import Lock

import numpy as np
from scipy.spatial.transform import Rotation
from yourdfpy import URDF

from .calibration import CameraKinematics
from .client import PROTOCOL_JOINT_NAMES


@dataclass(frozen=True)
class Mount:
    parent_link: str
    mount_cv: np.ndarray
    ros_to_urdf: tuple
    joint_compensation: None = None
    distortion: tuple = ()


class MobileRig(CameraKinematics):
    """Camera geometry relative to the moving torso, never the floor frame."""

    base_link = "base_Link"
    nominal = True

    def __init__(self, vendor):
        self._model = URDF.load(str(vendor), load_meshes=False, build_collision_scene_graph=False)
        self._fk_lock = Lock()
        self.provenance = {"urdf": {"path": str(vendor)}, "source": "nominal"}
        # D455 housing axes in the B mesh are down, left, forward. The vendor
        # optical child instead points down. Offset from stereo origin to RGB.
        head = self._model.get_transform("d455_Link", "head_pitch_Link").copy()
        head = head @ np.array([[0, 1, 0, 0], [-1, 0, 0, -.059], [0, 0, 1, 0], [0, 0, 0, 1]])
        names = PROTOCOL_JOINT_NAMES
        self.cameras = {"head": Mount("head_pitch_Link", head, tuple((n, n) for n in names[14:]))}
        # Nominal D405 bracket. Keep the planner's collision geometry independent.
        c, s = np.cos(np.pi / 12), np.sin(np.pi / 12)
        wrist = np.eye(4)
        wrist[:3, :3] = [[0, -c, -s], [-1, 0, 0], [0, s, -c]]
        wrist[:3, 3] = [0.073195, 0, -0.089676] - wrist[:3, :3] @ [0.009, 0, -0.0078]
        for i, (key, letter) in enumerate((("left_wrist", "L"), ("right_wrist", "R"))):
            arm = names[i*7:i*7+7]
            ros = [f"{joint}_{letter}_Joint" for joint in ("abad", "hip", "yaw", "knee")]
            mapping = tuple(zip(ros + list(arm[4:]), arm, strict=True))
            self.cameras[key] = Mount(f"wrist_roll_{letter}_Link", wrist.copy(), mapping)

    def add_reference(self, source, reference, *, right_pitch_deg=0.0):
        """Optical transforms only. Keep this robot's FK, feedback and collision model."""
        if reference.provenance["robot_accid"] != source:
            raise ValueError("Camera mount reference does not match the source profile")
        delta = {}
        for name, mount in self.cameras.items():
            other = reference.cameras[name]
            if other.parent_link != mount.parent_link:
                raise ValueError(f"Incompatible {name} camera parent")
            delta[name] = np.linalg.inv(mount.mount_cv) @ other.mount_cv
        self.mount_source = source
        self.preview_offsets = {"nominal": {}, "reference": delta}
        if np.trace(delta["left_wrist"][:2, :2]) < 0:
            self.preview_offsets["left180"] = {
                **delta, "left_wrist": delta["left_wrist"] @ np.diag([-1., -1., 1., 1.])
            }

        self.preview_default = "left180" if "left180" in self.preview_offsets else "reference"
        self.right_pitch_deg = right_pitch_deg
        if right_pitch_deg:
            # Postmultiply in the optical frame to keep the camera centre fixed.
            pitch = np.eye(4)
            pitch[:3, :3] = Rotation.from_euler("x", right_pitch_deg, degrees=True).as_matrix()
            previous = self.preview_offsets[self.preview_default]
            self.preview_offsets["adjusted"] = {
                **previous, "right_wrist": previous["right_wrist"] @ pitch
            }
            self.preview_default = "adjusted"

    def pose_cv(self, name, joints):
        spec = self.cameras[name]
        q = {joint: float(joints[ros]) for ros, joint in spec.ros_to_urdf}
        return self.camera_poses(q)[name]
