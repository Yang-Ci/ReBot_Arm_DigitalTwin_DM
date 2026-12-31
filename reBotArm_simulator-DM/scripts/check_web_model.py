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


def check_teaching(page):
    """Use the actual record, export and replay buttons with ROS disconnected."""
    page.evaluate("""() => {
        window.chooseMode = mode => {
            const select = document.querySelector('#teach-hardware-mode');
            select.value = mode;
            select.dispatchEvent(new Event('change'));
        };
        window.teachButton = id => document.querySelector('#teach-' + id).click();
        reBotSim.onCommand(cmd => {
            if (cmd.type === 'teaching-replay') window.replay = cmd;
        });
        chooseMode('endpoint');
        teachButton('record');
    }""")
    marker = page.locator('#drag-marker .tcp-origin')
    marker.wait_for(state='visible')
    marker.hover()
    start = page.evaluate('reBotSim.getAngles()')
    rect = marker.bounding_box()
    page.mouse.down()
    page.mouse.move(rect['x'] + rect['width']/2 + 28, rect['y'] + rect['height']/2 - 18, steps=12)
    page.mouse.up()
    page.wait_for_function('a => Math.abs(reBotSim.getAngles().joint1 - a.joint1) > .001 || '
                           'Math.abs(reBotSim.getAngles().joint3 - a.joint3) > .001', arg=start)
    page.wait_for_function("!document.querySelector('#drag-marker').classList.contains('dragging')")
    page.evaluate("teachButton('record')")
    end = page.evaluate("reBotSim.getTeachingWaypoints()")
    assert len(end) == 1 and end[0]['joints'] == page.evaluate('reBotSim.getAngles()')
    with page.expect_download():
        page.evaluate("teachButton('export')")
    data = page.evaluate("JSON.parse(document.querySelector('#teach-export-text').value)")
    assert data['mode'] == 'endpoint' and data['count'] == len(data['waypoints']) == 1
    assert data['waypoints'][0]['positions'] == [end[0]['joints'][k] for k in data['joint_names']]
    page.evaluate("""data => {
        reBotSim.importTeachingText(JSON.stringify(data));
        teachButton('replay');
    }""", data)
    assert page.evaluate("replay.mode === 'endpoint' && replay.waypoints.length === 1 && "
                         "replay.waypoints[0].t === 3000")
    page.evaluate("""() => {
        reBotSim.stopMotion();
        chooseMode('path');
        teachButton('record');
        reBotSim.setAngles({joint1: -.4}, {emit: false});
    }""")
    page.wait_for_function('reBotSim.getTeachingWaypoints().length >= 2')
    page.evaluate("""() => {
        reBotSim.setAngles({joint1: .2}, {emit: false});
        teachButton('record');
    }""")
    path = page.evaluate('reBotSim.getTeachingWaypoints()')
    assert len(path) >= 3
    page.evaluate("chooseMode('endpoint')")
    assert page.evaluate('reBotSim.getTeachingWaypoints()') == path[-1:]
    page.evaluate("chooseMode('path')")
    assert page.evaluate('reBotSim.getTeachingWaypoints()') == path
    print('TCP drag, endpoint export/replay and full path selection OK')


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
        check_teaching(page)
        browser.close()


if __name__ == '__main__':
    main()
