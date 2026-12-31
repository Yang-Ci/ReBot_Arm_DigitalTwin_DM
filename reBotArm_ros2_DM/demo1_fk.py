#!/usr/bin/env python3
"""Demo 1: 正运动学 -- 已知关节角，求末端位姿

不需要启动 ROS2 仿真，纯 MuJoCo Python 调用。
只加载 B601-DM 机械臂本体。
"""
from pathlib import Path
import sys

import mujoco
import numpy as np

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

# 三组测试姿态（弧度）
TEST_POSES = [
    [0, 0, 0, 0, 0, 0],
    [0, -0.5, -1.0, 0, 0, 0],
    [0, -0.8, -1.5, 0.5, 0, 0],
]


def find_model():
    """在本地工程和 ROS 安装目录中查找 DM 本体。"""
    here = Path(__file__).resolve().parent
    roots = [
        here.parent / "reBot_Arm_description",
        here / "install/rebotarm_description/share/rebotarm_description",
    ]
    try:
        from ament_index_python.packages import get_package_share_directory
        roots.append(Path(get_package_share_directory("rebotarm_description")))
    except (ImportError, LookupError):
        pass

    relative = Path("DM/mjcf/dm_arm.xml")
    for root in roots:
        path = root / relative
        if path.is_file():
            return str(path.resolve()), "DM"
    sys.exit(f"未找到 B601-DM 模型，请检查 reBot_Arm_description/{relative} 或 ROS 工作区。")


def main():
    xml_path, version = find_model()
    print(f"模型 {version}  {Path(xml_path).name}")

    model = mujoco.MjModel.from_xml_path(xml_path)
    data = mujoco.MjData(model)

    tcp = data.site("tcp")

    for i, angles in enumerate(TEST_POSES):
        # 按关节名称设置六轴角度。
        for j, name in enumerate(ARM_JOINTS):
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if jid >= 0:
                data.qpos[int(model.jnt_qposadr[jid])] = angles[j]

        mujoco.mj_forward(model, data)

        pos = tcp.xpos
        mat = tcp.xmat.reshape(3, 3)

        print(f"\n--- 姿态 {i + 1} ---")
        print(f"关节角: {angles}")
        print(f"TCP 位置: x={pos[0]:.4f}, y={pos[1]:.4f}, z={pos[2]:.4f}")
        print("TCP 旋转矩阵:")
        for r in range(3):
            print(f"  [{mat[r, 0]:.4f} {mat[r, 1]:.4f} {mat[r, 2]:.4f}]")


if __name__ == "__main__":
    main()
