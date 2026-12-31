#!/usr/bin/env python3
"""Refresh DM gripper visuals without merging fixed and rotating parts.

Without --upstream, restore the four original contact components of each
finger from its packaged full-finger STL. Pass --upstream /path/to/DM to
refresh STEP details and phased pinion meshes from the official export.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import shutil
import struct
from xml.etree import ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
MESH_DIR = ROOT.parent / "reBot_Arm_description/DM/meshes/visual"

# The DM split-contact exporter already associates each crossed rack with its
# own finger. The raw pre-split CAD export had a different order.
FINGER_RANGES = {
    "finger_black": (0, 1142),
    "carriage_grey": (1142, 400),
    "travel_stop_yellow": (1542, 1080),
    "rack_metal": (2622, 2148),
}


def read_binary_stl(path: Path) -> list[bytes]:
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"STL is too short: {path}")
    triangle_count = struct.unpack_from("<I", data, 80)[0]
    expected_size = 84 + triangle_count * 50
    if len(data) != expected_size:
        raise ValueError(
            f"Expected binary STL size {expected_size}, got {len(data)}: {path}"
        )
    return [data[84 + index * 50 : 84 + (index + 1) * 50] for index in range(triangle_count)]


def write_binary_stl(path: Path, triangles: list[bytes], label: str) -> None:
    header = f"reBot coloured visual: {label}".encode("ascii")[:80].ljust(80, b" ")
    payload = header + struct.pack("<I", len(triangles)) + b"".join(triangles)
    path.write_bytes(payload)
    print(f"{path.name}: {len(triangles)} triangles")


def take(records: list[bytes], start: int, count: int) -> list[bytes]:
    end = start + count
    if start < 0 or end > len(records):
        raise ValueError(f"Triangle range {start}:{end} exceeds {len(records)}")
    return records[start:end]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream", type=Path, help="Seeed reBot_Arm_description/DM")
    args = parser.parse_args()
    if args.upstream:
        robot = ET.parse(args.upstream / "urdf/reBot_Arm_DM.urdf")
        for link in ("end_link", "finger_left_link", "finger_right_link", "gripper_pinion"):
            for mesh in robot.findall(f"link[@name='{link}']/visual/geometry/mesh"):
                source = (args.upstream / "urdf" / mesh.get("filename")).resolve()
                if not source.is_relative_to((args.upstream / "meshes").resolve()):
                    raise ValueError(f"Invalid mesh path: {source}")
                shutil.copyfile(source, MESH_DIR / source.name)
        return

    for side in ("left", "right"):
        source = MESH_DIR.parent / "collision" / f"{side}_finger.stl"
        records = read_binary_stl(source)
        if len(records) != 4770 or not source.read_bytes().startswith(b"B601-DM finger with its own crossed rack"):
            raise ValueError(f"Unrecognized finger layout: {source}")
        for finish, (start, count) in FINGER_RANGES.items():
            folder = MESH_DIR.parent / "collision" if finish == "travel_stop_yellow" else MESH_DIR
            path = folder / f"colored_{side}_finger_{finish}.stl"
            triangles = take(records, start, count)
            if not path.exists() or path.read_bytes()[84:] != b"".join(triangles):
                write_binary_stl(path, triangles, f"{side} finger {finish}")


if __name__ == "__main__":
    main()
