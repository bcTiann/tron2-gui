"""Combine the official DAM platform with the articulated B grippers for arm planning."""

from xml.etree import ElementTree as ET

import mujoco as mj


def mobile_spec(xml, retraction_mm):
    """Freeze the measured column extension for this arm plan, in the base_Link frame."""
    if not 0 <= retraction_mm <= 611:
        raise ValueError("Lift reading outside the DAM model")
    root = ET.parse(xml)
    mobile = xml.parents[2] / "DAM_TRON2B"
    dam = ET.parse(mobile / "xml/robot.xml")
    base = root.find("worldbody/body[@name='base_Link']")
    mount = dam.find("worldbody/body[@name='base_Link']")
    for joint in base.iter("joint"):
        name = joint.get("name", "")
        if "grasper" in name:
            continue
        original = mount.find(f".//joint[@name='{name}']")
        body = name.replace("_Joint", "_Link")
        a = base.find(f".//body[@name='{body}']")
        b = mount.find(f".//body[@name='{body}']")
        if (
            original is None
            or a is None
            or b is None
            or a.attrib != b.attrib
            or joint.get("axis") != original.get("axis")
        ):
            raise ValueError(f"Mobile and articulated B chains differ at {name}")

    base.remove(base.find("body[@name='base_2_Link']"))
    platform = mount.find("body[@name='lift_platform_Link']")
    base.append(platform)
    column = platform.find("body[@name='lift_stand_Link']")
    for body, dz in ((base, -retraction_mm), (column, retraction_mm)):
        x, y, z = map(float, (mount if body is base else body).get("pos").split())
        body.set("pos", f"{x} {y} {z + dz / 1000}")

    # No movable base or wheel DOFs in a joint-space arm plan. Preserve
    # the vendor's collision meshes, boxes and contact exclusions.
    meshes = set()
    for link in platform.iter("body"):
        for node in list(link):
            if node.tag in ("joint", "inertial") or node.get("class") == "visual":
                link.remove(node)
            elif node.get("mesh"):
                meshes.add(node.get("mesh"))
    for mesh in dam.findall("asset/mesh"):
        if mesh.get("name") in meshes:
            mesh.set("file", str(mobile / "meshes" / mesh.get("file")))
            root.find("asset").append(mesh)
    contact = root.find("contact")
    removed = {"base_2_Link", "base_3_Link"}
    for pair in list(contact):
        if removed.intersection(pair.attrib.values()):
            contact.remove(pair)
    names = {link.get("name") for link in platform.iter("body")}
    for pair in dam.findall("contact/exclude"):
        if names.intersection(pair.attrib.values()):
            contact.append(pair)
    return mj.MjSpec.from_string(ET.tostring(root.getroot(), encoding="unicode"))
