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
    def __init__(self, api, root, urdf):
        self.lower = api.add_frame("/dam/lower", show_axes=False)
        self.fixed = api.add_frame("/dam/upper", show_axes=False)
        limit = ElementTree.parse(root / "urdf/robot.urdf").find("joint[@name='lift_Joint']/limit")
        self.travel = round(1000 * (float(limit.get("upper")) - float(limit.get("lower"))))
        self.previews = {}
        parts = geometry(root)
        self.shapes = lift_shapes(urdf, parts["platform"])
        for key, (points, faces) in parts.items():
            parent = self.fixed if key == "platform" else self.lower
            api.add_mesh_simple(parent.name + "/" + key, points, faces, color=COLORS[key])

    def update(self, lift, visible):
        # The URDF chain points from the shoulders down. Retracting the
        # column brings the lower assembly up in this coordinate system.
        if lift and lift.get("status") == "ok" and "travel" in lift:
            self.lower.position = (0.0, 0.0, (lift["travel"] - lift["mm"]) / 1000)
        self.lower.visible = self.fixed.visible = visible

    def preview(self, client, uid, generation, height, urdf):
        """The ghost belongs to this viewer. Never mutate the arm solver or its shared URDF."""
        if height is None:
            if uid in self.previews:
                self.previews[uid].hide()
            return
        if uid not in self.previews:
            self.previews[uid] = LiftGhost(client.scene, self.shapes, urdf)
        ghost = self.previews[uid]
        ghost.target = height
        ghost.generation = generation

    def draw_previews(self, generation, offline, lift, pose, visible):
        for ghost in self.previews.values():
            if ghost.generation != generation:
                ghost.hide()
            if ghost.target is None:
                continue
            if offline:
                # The offline model starts fully extended. It has no hardware readings.
                current = self.travel
                travel = self.travel
            elif lift and lift.get("status") == "ok" and "travel" in lift:
                current, travel = lift["mm"], lift["travel"]
            else:
                ghost.hide()
                continue
            if not 0 <= ghost.target <= travel:
                ghost.hide()
                continue
            ghost.draw(current, pose, visible)


def lift_shapes(urdf, platform):
    """Small link-local hulls, for display only. Reuse the meshes across viewers."""
    import trimesh
    from .camera_edit import support

    graph = urdf.scene.graph
    shapes = []
    for node in graph.nodes_geometry:
        parent = graph.transforms.parents[node]
        local, key = graph.get(node, parent)
        mesh = urdf.scene.geometry[key]
        hull = trimesh.convex.convex_hull(support(mesh.vertices))
        hull.apply_transform(local)
        shapes.append((parent, hull.vertices, hull.faces))
    shapes.append((None, *platform))
    return shapes


class LiftGhost:
    def __init__(self, api, shapes, urdf):
        import yourdfpy
        from .scene import GOLD

        self.model = yourdfpy.URDF(robot=urdf.robot, load_meshes=False)
        self.pose = self.target = self.generation = None
        self.root = api.add_frame("/lift-preview", show_axes=False, visible=False)
        self.links = []
        for i, (link, vertices, faces) in enumerate(shapes):
            mesh = api.add_mesh_simple(
                f"{self.root.name}/{i}", vertices, faces, color=GOLD,
                opacity=0.28 if link else 0.72, cast_shadow=False,
            )
            if link:
                self.links.append((link, mesh))
        api.add_line_segments(
            self.root.name + "/guide", np.array([[[-0.04, 0.08, 0], [-0.16, 0.52, 0]]]),
            GOLD, thickness=2, thickness_units="screen",
        )
        self.label = api.add_label(
            self.root.name + "/height", "", position=(-0.16, 0.52, 0), anchor="center-left",
        )

    def hide(self):
        self.target = None
        self.root.visible = False

    def draw(self, current, pose, visible):
        from .scene import joint_values, quat

        # Everything is in the current shoulder frame. Positive changes go UP.
        dz = (self.target - current) / 1000
        self.root.visible = visible and abs(dz) >= 0.0005
        if not self.root.visible:
            return
        if self.pose != pose:
            joints = joint_values(pose[:16], pose[16:])
            self.model.update_cfg(np.array([joints.get(j, 0.0) for j in self.model.actuated_joint_names]))
            for name, mesh in self.links:
                transform = self.model.get_transform(name)
                mesh.position = transform[:3, 3]
                mesh.wxyz = quat(transform[:3, :3])
            self.pose = pose
        self.root.position = (0, 0, dz)
        self.label.text = f"升降目标 · Lift {self.target:g} mm"
