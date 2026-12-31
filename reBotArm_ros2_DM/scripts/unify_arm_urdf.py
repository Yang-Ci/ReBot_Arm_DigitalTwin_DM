#!/usr/bin/env python3
"""Rebuild arm visuals from the local DM STEP meshes and canonical URDF palette.

Preserve the gripper, joints, inertials and collision geometry.
"""

from __future__ import annotations

import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
URDF_DIR = ROOT.parent / "reBot_Arm_description/DM/urdf"
MESH_DIR = ROOT.parent / "reBot_Arm_description/DM/meshes/visual"

URDF = URDF_DIR / "reBot_Arm_DM.urdf"

# The official URDF is the palette. Use the installed STEP mesh names for
# each arm link, keeping gripper transmission and collision definitions intact.
ARM_LINKS = ("base_link", *(f"link{i}" for i in range(1, 7)))


def arm_finishes(link: str, materials: set[str]) -> list[str]:
    prefix = f"colored_{link}_"
    finishes = sorted(f.stem[len(prefix):] for f in MESH_DIR.glob(prefix + "*.stl")
                      if f.stem[len(prefix):] in materials)
    if "fastener_steel" not in finishes:
        raise ValueError(f"Missing DM v1.1 STEP finishes on {link}")
    return finishes


def visual_block(link: str, material: str) -> str:
    return (
        f'    <visual name="{link}_{material}">\n'
        '      <origin xyz="0 0 0" rpy="0 0 0" />\n'
        "      <geometry>\n"
        f'        <mesh filename="../meshes/visual/colored_{link}_{material}.stl" />\n'
        "      </geometry>\n"
        f'      <material name="{material}" />\n'
        "    </visual>"
    )


def build() -> str:
    robot = ET.fromstring(URDF.read_text(encoding="utf-8-sig"))
    materials = {m.get("name") for m in robot.findall("material")}
    for link in ARM_LINKS:
        parts = arm_finishes(link, materials)
        link_el = next(l for l in robot.findall("link") if l.get("name") == link)
        for visual in link_el.findall("visual"):
            link_el.remove(visual)
        inertial_idx = next(
            i for i, child in enumerate(link_el) if child.tag == "inertial"
        )
        for offset, material in enumerate(parts, start=1):
            block = ET.fromstring(visual_block(link, material))
            link_el.insert(inertial_idx + offset, block)

    indent(robot)
    return ET.tostring(robot, encoding="unicode", xml_declaration=True)


def indent(elem: ET.Element, level: int = 0) -> None:
    spacing_outer = "  " * level
    spacing_inner = "  " * (level + 1)
    children = list(elem)
    if children:
        if not elem.text or not elem.text.strip():
            elem.text = "\n" + spacing_inner
        for i, child in enumerate(children):
            indent(child, level + 1)
            if i == len(children) - 1:
                child.tail = "\n" + spacing_outer
            else:
                child.tail = "\n" + spacing_inner
    else:
        if level and (not elem.tail or not elem.tail.strip()):
            elem.tail = "\n" + spacing_outer


def main() -> None:
    if not URDF.is_file():
        raise SystemExit(f"URDF not found: {URDF}")

    backup = URDF.with_suffix(".urdf.bak")
    shutil.copyfile(URDF, backup)

    content = build()
    URDF.write_text(content.replace("\r", ""), encoding="utf-8")

    print(f"written: {URDF}")
    print(f"backup:  {backup}")
    print("Updated the base and six arm links from the DM STEP meshes")


if __name__ == "__main__":
    main()
