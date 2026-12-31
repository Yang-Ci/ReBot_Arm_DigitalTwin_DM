"""Offline consistency checks for the B601-DM description and MuJoCo scenes."""
import argparse
from pathlib import Path
import re
from xml.etree import ElementTree as ET

import mujoco
import numpy as np


SRC = Path(__file__).resolve().parents[1] / "src"
DESCRIPTION = SRC / "rebotarm_bringup/description"
MODELS = SRC / "rebotarm_mujoco/models"
URDF = DESCRIPTION / "urdf/ReBot_Arm_DM.urdf"
PREFIX = "package://rebotarm_bringup/description/meshes/"


def compare_upstream(source):
    # The ROS packages keep a flat STL directory. Preserve the upstream
    # geometry, inertia, limits and tool frames verbatim.
    text = (source / "urdf" / URDF.name).read_text(encoding="utf-8-sig")
    expected = re.sub(r"\.\./meshes/(visual|shared|collision)/", PREFIX, text)
    assert URDF.read_text() == expected, "URDF diverged from Seeed"
    files = list((source / "meshes").glob("*/*"))
    assert files
    for asset in files:
        folder = MODELS / "contacts" if asset.suffix == ".xml" else DESCRIPTION / "meshes"
        assert (folder / asset.name).read_bytes() == asset.read_bytes(), asset
    for scene in (source / "mjcf").glob("*.xml"):
        xml = scene.read_text().replace("../meshes/mujoco_collision/", "contacts/")
        expected = re.sub(r'file="(visual|shared|collision|mujoco_collision)/', 'file="', xml)
        assert (MODELS / scene.name).read_text() == expected, scene
    print(f"Seeed DM matches: URDF, {len(files)} mesh/contact files and MJCF scenes")


def check_model():
    robot = ET.parse(URDF).getroot()
    for mesh in robot.iter("mesh"):
        uri = mesh.attrib["filename"]
        assert uri.startswith(PREFIX) and (DESCRIPTION / "meshes" / uri[len(PREFIX):]).is_file(), uri
    for variant in ("colored", "stl"):
        model = mujoco.MjModel.from_xml_path(str(MODELS / f"rebotarm_b601_{variant}.xml"))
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
        print(f"{variant}: {model.ngeom} geoms, 100 steps OK")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream", type=Path, help="Seeed reBot-DevArm/Rebot_Arm_description/DM")
    args = parser.parse_args()
    if args.upstream:
        compare_upstream(args.upstream)
    check_model()
