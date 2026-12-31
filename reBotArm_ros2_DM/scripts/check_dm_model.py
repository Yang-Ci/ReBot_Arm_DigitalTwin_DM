"""Offline consistency checks for the B601-DM description, arm and grasp scene."""
import argparse
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/rebotarm_mujoco"))
from rebotarm_mujoco.wrist_cameras import CAMERA_MODELS, WristCameraAssemblies, load_with_wrist_camera

DESCRIPTION = Path(__file__).resolve().parents[2] / "reBot_Arm_description/DM"
MODELS = DESCRIPTION / "mjcf"
ARM = "dm_arm.xml"
SCENE = "dm_grasp_scene.xml"
URDF = DESCRIPTION / "urdf/reBot_Arm_DM.urdf"


def compare_upstream(source):
    files = [p for folder in ("mjcf", "urdf", "config", "meshes", "licenses")
             for p in (DESCRIPTION / folder).rglob("*") if p.is_file()]
    files += list((DESCRIPTION.parent / "Camera/mjcf").glob("*.xml"))
    for local in files:
        upstream = source.parent / local.relative_to(DESCRIPTION.parent)
        if local.suffix.lower() == ".stl":
            assert local.read_bytes() == upstream.read_bytes(), local
        else:
            assert local.read_text(encoding="utf8") == upstream.read_text(encoding="utf8"), local
    print(f"DM matches upstream: {len(files)} files including wrist optics")


def check_model():
    robot = ET.parse(URDF).getroot()
    for mesh in robot.iter("mesh"):
        path = (URDF.parent / mesh.attrib["filename"]).resolve()
        assert path.is_relative_to(DESCRIPTION / "meshes") and path.is_file(), path
    for filename in (ARM, SCENE):
        check_entry(robot, filename)


def check_entry(robot, filename):
    path = MODELS / filename
    bare = mujoco.MjModel.from_xml_path(str(path))
    assert bare.ncam == int(filename == SCENE)
    model = load_with_wrist_camera(path)
    assert model.ncam == bare.ncam + 1
    np.testing.assert_array_equal(model.body_mass, bare.body_mass)
    np.testing.assert_array_equal(model.actuator_ctrlrange, bare.actuator_ctrlrange)
    # Preserve the original ordering of the three free objects, arm and fingers.
    grasp = filename == SCENE
    assert (model.nq, model.nv) == ((30, 27) if grasp else (9, 9))
    assert model.joint("joint1").qposadr[0] == (21 if grasp else 0)
    assert model.joint("joint1").dofadr[0] == (18 if grasp else 0)
    if grasp:
        assert model.camera("overhead_rgb").id == 0
        for body in ("task_table", "red_cube", "blue_block", "yellow_cylinder", "ik_target"):
            assert model.body(body).id > 0
    cameras = WristCameraAssemblies(model, path)
    assert cameras.active == "none"
    assert model.camera("wrist_rgb").bodyid[0] == model.body("end_link").id
    for name in (*CAMERA_MODELS, "none"):
        cameras.select(name)
        for variant in CAMERA_MODELS:
            enabled = int(variant == name)
            assert np.all(model.geom_contype[cameras.contacts[variant]] == enabled)
            assert np.all(model.geom_conaffinity[cameras.contacts[variant]] == enabled)
            assert np.all(model.geom_rgba[cameras.geoms[variant], 3] == enabled)
        if name != "none":
            np.testing.assert_allclose(model.cam_pos[cameras.camera_id], cameras.definitions[name]["camera"]["pos"])
    assert model.nu == 7
    assert [model.actuator(i).name for i in range(model.nu)] == [f"joint{i}_motor" for i in range(1, 8)]
    # Raw MJCF must show the same colors before the ROS runtime applies the URDF palette.
    for material in robot.findall("material"):
        rgba = np.fromstring(material.find("color").get("rgba"), sep=" ")
        np.testing.assert_allclose(model.material(material.get("name") + "_mat").rgba, rgba)
    data = mujoco.MjData(model)
    for joint in robot.findall("joint"):
        limit = joint.find("limit")
        if limit is None:
            continue
        bounds = [float(limit.get(k)) for k in ("lower", "upper")]
        np.testing.assert_allclose(model.joint(joint.get("name")).range, bounds)
    for follower, equality in (("finger_right", "opposed_racks"), ("pinion_joint", "rack_pinion")):
        mimic = robot.find(f"joint[@name='{follower}']/mimic")
        assert mimic.get("joint") == "finger_left"
        np.testing.assert_allclose(model.equality(equality).data[1], float(mimic.get("multiplier")))
    np.testing.assert_allclose(model.site("tcp").pos, [0, 0, 0])
    np.testing.assert_allclose(model.site("grasp_center").pos, [-0.032, 0, 0])
    mujoco.mj_step(model, data, 100)
    assert np.isfinite(data.qpos).all() and not any(w.number for w in data.warning)
    print(f"{filename}: {model.ngeom} geoms, {model.nu} motors, 100 steps OK")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream", type=Path, help="Seeed reBot-DevArm/reBot_Arm_description/DM")
    args = parser.parse_args()
    if args.upstream:
        compare_upstream(args.upstream)
    check_model()
