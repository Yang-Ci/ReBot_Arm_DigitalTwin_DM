# reBot Arm B601-DM Web Simulator

Web simulator for the ROS2 reBot Arm B601-DM model. In this repository it is
part of a monorepo and reads the URDF and arm meshes from `../reBot_Arm_description/DM/`. Keep both directories together.

The console loads all six arm joints, both fingers and the pinion from the DM
URDF. J7 represents total jaw opening from 0 to 100 mm. The server builds a
compressed visual mesh bundle on demand and supports individual STL requests.
The browser keeps saved poses locally, separately from RS poses.

## DM appearance

The Web client uses the DM v1.1 STEP surfaces and the same 13 material names
as the ROS URDF and MuJoCo model. The lettering is part of the arm mesh.
A local reflection environment lights the metal finishes. Surface normals
follow curved parts while keeping the edges of the milled plates sharp.
No external textures or lighting services are required.

## Optional wrist camera

Keep `../reBot_Arm_description/Camera/` alongside `DM/`. The page starts with no
wrist camera. Use **Layers → Wrist camera** to preview the D405, D435i,
Gemini 2 or UVC32 assembly. Offline previews render the simulated view locally.
When the DM simulation reports its current selection, the same control requests
a change and shows the MuJoCo stream once the simulation confirms the model.
Select **No camera** to remove the assembly and close its preview.

## Run

```bash
npm start
```

Open [the DM console](http://localhost:3001). Set `REBOTARM_WEB_HOST=127.0.0.1`
to listen on loopback only. Run `npm test` to verify mesh geometry, display
filtering, command damping and trajectory timing.

With the server running and Python MuJoCo, NumPy and Playwright Chromium installed,
run `python3 scripts/check_web_model.py` to compare three poses against MuJoCo.
The test disables WebSocket connections.

## HTTPS and PWA

The service worker caches the application shell on HTTPS or localhost.
Model and ROS data need a running server.

Browsers block `ws://` WebSocket connections from HTTPS pages (mixed content).
If you serve the panel over HTTPS, keep the ROS connection scheme aligned:

```text
HTTPS page -> use wss:// for rosbridge, or proxy rosbridge through the same HTTPS origin
HTTP page  -> ws:// works for LAN testing
```

### Local HTTPS on Windows

Generate a local development certificate:

```powershell
npm run cert:dev
```

The certificate is bound to the LAN IP printed by the script. If your phone uses
a different computer IP, regenerate it explicitly:

```powershell
pwsh -ExecutionPolicy Bypass -File scripts/create-dev-cert.ps1 -HostIp 192.168.x.x
```

Start the HTTPS server:

```powershell
npm run start:https
```

Then open the LAN URL printed by the server, for example:

```text
https://192.168.x.x:3443
```

If Android says the connection is not secure, the phone does not trust the local
certificate yet. Copy `.certs/rebotarm-local-root-ca.cer` to the phone and
install it as a trusted CA certificate in Android settings, then reopen the HTTPS
URL.

Treat that root certificate like a development key: install only the one you
generated yourself, use it only on your own LAN, and remove it from the phone
when you no longer need it.

## ROS2 bridge to Ubuntu VM

Default WebSocket target:

```text
ws://<Ubuntu 主机实际 IP>:9090
```

>`start_rebot_mujoco_all.sh` 启动时打印的 `web URL` 即为当前主机实际 IP。

On Ubuntu 24.04 + ROS2 Jazzy, start the ROS side:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/reBot_Arm_DigitalTwin_DM/reBotArm_ros2_DM
colcon build --symlink-install
source install/setup.bash
ros2 launch rebotarm_bringup fake_bringup.launch.py
```

In another Ubuntu terminal, start rosbridge:

```bash
source /opt/ros/jazzy/setup.bash
source ~/reBot_Arm_DigitalTwin_DM/reBotArm_ros2_DM/install/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090 address:=0.0.0.0
```

From Windows, open the simulator and click `连接 ROS`. Keep `允许网页向真实机械臂发控制` off until the fake driver mirrors correctly.

The simulator reads the ROS2 model from:

```text
../reBot_Arm_description/DM/urdf/reBot_Arm_DM.urdf
../reBot_Arm_description/DM/meshes
```

## Motion and feedback

With real feedback mirroring enabled, the solid arm tracks filtered measurements
and a translucent arm shows slider targets. Teaching records the unfiltered
feedback. The control switch gates outgoing movement commands. Re-enable it
after reconnecting. Slider damping applies to arm joints only.

For Cartesian targets, see the [DM frame migration notes](../README.md#dm-model-and-tool-frames).
