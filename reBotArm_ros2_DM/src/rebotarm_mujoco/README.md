# reBotArm MuJoCo real2sim

This package mirrors `/rebotarm/joint_states` into a MuJoCo model. The first
version is read-only from the robot side: it does not command real hardware.

## Run

```bash
cd ~/reBotArm_ros2_DM
source scripts/source_rebotarm_env.sh
colcon build --symlink-install --packages-select rebotarm_description rebotarm_mujoco
source install/setup.bash
./scripts/start_real2sim.sh
```

## Model and controls

[`dm_arm.xml`](../../../reBot_Arm_description/DM/mjcf/dm_arm.xml) contains the colored arm, gripper,
seven motors and contact includes. The material colors match
the URDF even when the XML is opened without ROS. The FK demo uses this entry.

[`dm_grasp_scene.xml`](../../../reBot_Arm_description/DM/mjcf/dm_grasp_scene.xml) includes the arm
after the task bodies, preserving the original state order. All five ROS
launch files that load a model default to this scene, including the overhead
camera, IK target and three free objects. The old `REAL2SIM_MODEL` and
`MUJOCO_TORQUE_MODEL` choices (`stl`, `legacy`, `kinematic` and `colored`)
all use this scene. Old bundled model paths are redirected inside the package.
External files still work through `REAL2SIM_MODEL_PATH`,
`REAL2SIM_JOINT_MAP_FILE`, `MUJOCO_TORQUE_MODEL_PATH` and
`MUJOCO_TORQUE_JOINT_MAP_FILE`.

In standalone MuJoCo, `data.ctrl[:6]` commands torques in N·m (±27 for J1–J3,
±7 for J4–J6). `data.ctrl[6]` commands gripper force in N (±64). Positive
values open the jaws. The tendon splits the force equally between the slides.
The ROS torque and grasp nodes still drive `qfrc_applied` and clear `ctrl`
each step to prevent the viewer's motor commands from adding a second force.

`start_real2sim.sh` opens the MuJoCo viewer and mirrors `/rebotarm/joint_states`.
Run `start_joint_slider_gui.sh`, fake bringup, or a real controller in another
terminal to publish that topic.

The slider GUI also exposes controller gravity compensation controls. They call:

```bash
ros2 service call /rebotarm/gravity_compensation/start std_srvs/srv/Trigger
ros2 service call /rebotarm/gravity_compensation/stop std_srvs/srv/Trigger
ros2 service call /rebotarm/gravity_compensation/status std_srvs/srv/Trigger
```

The main GUI uses the colored DM visual model. Rebuild the description and MuJoCo packages together to install the meshes, camera views and XML files.

```bash
colcon build --symlink-install --packages-select rebotarm_description rebotarm_mujoco
source install/setup.bash
./scripts/start_real2sim.sh
```

Both entry points use `joint_map_kinematic.yaml`, where the single ROS `finger_left`
joint drives both MuJoCo gripper slide joints:

```yaml
finger_left:
  targets:
    - mujoco: finger_left
      scale: 1.0
    - mujoco: finger_right
      scale: -1.0
```

For the DM gripper, `finger_left` is a prismatic joint in meters. Use values in
the `0.0` to `0.05` range. Larger values are clamped by the sync node to the
MJCF joint limits.

## MuJoCo tau_g compare and torque loop

Run the MuJoCo torque node:

```bash
./scripts/start_mujoco_torque_control.sh
```

By default it:

- loads `dm_grasp_scene.xml`.
- uses `/rebotarm/mujoco/target_joint_states` as the torque-loop target and `/rebotarm/joint_states` for comparison.
- computes MuJoCo gravity torques.
- loads `reBotArm_control_py` when available and compares SDK `tau_g`.
- publishes:
  - `/rebotarm/mujoco/tau_g`
  - `/rebotarm/mujoco/sdk_tau_g`
  - `/rebotarm/mujoco/tau_g_diff`
- runs a MuJoCo-only torque loop using `tau_g + PD` and publishes
  `/rebotarm/mujoco/joint_states`.

Send a pure MuJoCo target without touching hardware:

```bash
MUJOCO_TORQUE_TARGET_TOPIC=/rebotarm/mujoco/target_joint_states ./scripts/start_mujoco_torque_control.sh

ros2 topic pub --once /rebotarm/mujoco/target_joint_states sensor_msgs/msg/JointState \
"{name: [joint1, joint2, joint3, joint4, joint5, joint6], position: [0.0, -0.7, -0.8, 0.0, 0.5, 0.0]}"
```

Watch the comparison:

```bash
ros2 topic echo /rebotarm/mujoco/tau_g --once
ros2 topic echo /rebotarm/mujoco/sdk_tau_g --once
ros2 topic echo /rebotarm/mujoco/tau_g_diff --once
```

Useful environment variables:

```bash
MUJOCO_TORQUE_OPEN_VIEWER=false
MUJOCO_TORQUE_COMPARE_TOPIC=/rebotarm/joint_states
MUJOCO_TORQUE_TARGET_TOPIC=/rebotarm/joint_states
MUJOCO_TORQUE_LIMIT=18.0
```

## Wrist cameras

The overhead stream and color detector remain active. The [twin loader](rebotarm_mujoco/wrist_cameras.py)
starts without a wrist camera (`none`). Press **C** in the MuJoCo viewer or use
**Layers → Wrist camera** in the connected DM console. Choose `d405`, `d435i`,
`gemini2` or `uvc32` to switch the body, bracket, contact shapes and optical pose
together. Select `none` to disable the wrist image and contacts.

```bash
REBOTARM_WRIST_CAMERA_MODEL=d435i ./rebotarm start sim
```

Direct ROS launches accept `wrist_camera_model:=d435i`. The simulation publishes
the current selection on `/rebotarm/mujoco/wrist_camera_model` and receives
changes on `/rebotarm/mujoco/wrist_camera_model/set`. Both use `std_msgs/msg/String`.
The renderer follows the selection and publishes the wrist image and calibration on
demand using `/rebotarm/mujoco/wrist_rgb/image_raw` and
`/rebotarm/mujoco/wrist_rgb/camera_info`. The optical frame is `wrist_rgb_frame`.
The wrist image hides the TCP debug marker. The overhead view remains unchanged.

## Parameters

- `model_path`: MuJoCo MJCF model path.
- `joint_map_file`: YAML mapping from ROS joint names to MuJoCo joint names.
- `joint_state_topic`: defaults to `/rebotarm/joint_states`.
- `open_viewer`: open an interactive MuJoCo viewer, defaults to `true`.
- `sync_hz`: render/sync loop frequency, defaults to `60.0`.
- `smoothing_alpha`: `1.0` means direct tracking; lower values smooth motion.
- `stale_timeout`: stop applying stale joint states after this many seconds.
- `mujoco_torque_control` adds torque-loop parameters:
  - `target_joint_state_topic`
  - `compare_joint_state_topic`
  - `sim_joint_state_topic`
  - `mujoco_tau_g_topic`
  - `sdk_tau_g_topic`
  - `tau_g_diff_topic`
  - `control_hz`
  - `publish_hz`
  - `compare_log_hz`
  - `sdk_compare_enabled`
  - `torque_limit`
  - `kp`
  - `kd`
