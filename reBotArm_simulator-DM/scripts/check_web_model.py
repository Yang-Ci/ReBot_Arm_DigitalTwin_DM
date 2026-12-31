"""Compare the browser's DM tool and rack positions with MuJoCo, without ROS."""
import argparse
from pathlib import Path

import mujoco
import numpy as np
from playwright.sync_api import sync_playwright


ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / 'reBotArm_ros2_DM/src/rebotarm_mujoco/models/rebotarm_b601_colored.xml'
# Degrees for joints 1–6 and full jaw opening in millimetres.
POSES = [
    [0, 0, 0, 0, 0, 0, 0],
    [42, -25, -45, 32, 18, 0, 100],
    [18, -36, -26, -16, 45, 90, 45],
]


def check_pose(page, model, pose):
    data = mujoco.MjData(model)
    angles = {}
    for i, angle in enumerate(pose[:6], 1):
        name = f'joint{i}'
        angles[name] = float(np.deg2rad(angle))
        data.joint(name).qpos[0] = angles[name]
    angles['gripper'] = pose[6] / 1000
    mujoco.mj_forward(model, data)
    actual = page.evaluate("""angles => {
        const sim = window.reBotSim;
        sim.setAngles(angles, {emit: false});
        return {
            tcp: sim.getTcpPosition(),
            grasp_center: sim.getGraspTcpPosition(),
            ...sim.getVisualDiagnostics().gripper
        };
    }""", angles)
    for site in ('tcp', 'grasp_center'):
        xyz = [actual[site][key] for key in 'xyz']
        np.testing.assert_allclose(xyz, data.site(site).xpos, atol=1e-6, err_msg=site)
    travel = angles['gripper'] / 2
    ratio = model.equality('rack_pinion').data[1]
    np.testing.assert_allclose(
        [actual['leftTravel'], actual['rightTravel'], actual['pinionRad']],
        [travel, -travel, travel * ratio], atol=1e-7,
    )
    print(f'{pose}: TCP, grasp center, racks and pinion OK')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=3001, help='Local DM web server port')
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(MODEL))
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=['--enable-unsafe-swiftshader', '--use-angle=swiftshader'])
        page = browser.new_page()
        page.add_init_script("window.WebSocket = class { constructor() { throw Error('Offline test'); } };")
        page.goto(f'http://127.0.0.1:{args.port}/')
        page.wait_for_selector('#load-status.ready')
        for pose in POSES:
            check_pose(page, model, pose)
        browser.close()


if __name__ == '__main__':
    main()
