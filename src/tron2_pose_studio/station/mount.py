"""Verified DAM_TRON2B lower body, rendered relative to the arm base."""

from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation

COLORS = {
    "platform": (180, 190, 201),
    "mast": (108, 124, 142),
    "chassis": (46, 62, 77),
    "steering": (82, 99, 118),
    "wheel": (28, 34, 40),
    "sensors": (49, 162, 178),
}


def geometry(root):
    import trimesh

    robot = ElementTree.parse(root / "urdf/robot.urdf").getroot()
    frames = {"base_Link": np.eye(4)}
    groups = {k: [] for k in COLORS}
    for joint in robot.findall("joint"):
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")
        if parent not in frames or (parent == "base_Link" and child != "lift_platform_Link"):
            continue
        origin = joint.find("origin")
        local = np.eye(4)
        local[:3, :3] = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix()
        local[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
        frames[child] = frames[parent] @ local
        visual = robot.find(f"link[@name='{child}']/visual/geometry/mesh")
        mesh = trimesh.load(root / "meshes" / Path(visual.get("filename")).name)
        mesh.apply_transform(frames[child])
        group = {"lift_platform_Link": "platform", "lift_stand_Link": "mast"}.get(child, child.split("_")[0])
        groups[group if group in groups else "sensors"].append(mesh)
    result = {}
    for key, parts in groups.items():
        combined = trimesh.util.concatenate(parts)
        result[key] = (
            np.asarray(combined.vertices, dtype=np.float32),
            np.asarray(combined.faces, dtype=np.int32),
        )
    return result


class MountVisual:
    def __init__(self, api, root):
        self.lower = api.add_frame("/dam/lower", show_axes=False)
        self.fixed = api.add_frame("/dam/upper", show_axes=False)
        for key, (points, faces) in geometry(root).items():
            parent = self.fixed if key == "platform" else self.lower
            api.add_mesh_simple(parent.name + "/" + key, points, faces, color=COLORS[key])

    def update(self, lift, visible):
        # The URDF chain points from the shoulders down. Retracting the
        # column brings the lower assembly up in this coordinate system.
        if lift and lift.get("status") == "ok" and "travel" in lift:
            self.lower.position = (0.0, 0.0, (lift["travel"] - lift["mm"]) / 1000)
        self.lower.visible = self.fixed.visible = visible
