from __future__ import annotations

from collections import deque
import threading
from tempfile import NamedTemporaryFile
import time
import sys
from pathlib import Path
from typing import Optional

import numpy as np
import yaml

from .conversions import fk_to_pose

_G_MAX_DIST_M = 0.10
_G_ANGLE_OPEN = -5.0
_G_OPEN_SOFT_LIMIT = -5.0
_G_ARRIVE_TOL = 0.12
_G_TAU_MAX = 1.5
_G_DEFAULT_FORCE = 0.30
_G_CTRL_RATE = 50.0
_G_ASSIST_TORQUE_MAX = 0.08
_G_ASSIST_SPEED_MAX = 1.5
_G_ASSIST_LIMIT_MARGIN = 0.25
_GC_DEFAULT_KP = 1.5
_GC_DEFAULT_KD = 1.0
_GC_DEFAULT_TAU_SCALE = 1.0
_GC_DEFAULT_JOINT_DIRECTION = 1.0
_GC_DEFAULT_TORQUE_LIMIT = 0.0
_GC_DEFAULT_TRANSITION_DURATION = 0.5


class PoseRejected(RuntimeError):
    """The SDK rejected the measured feedback during takeover."""


class HardwareManager:
    """Owns the single RobotArm instance used by the ROS driver."""

    def __init__(
        self,
        arm_cfg: Optional[str] = None,
        gripper_cfg: Optional[str] = None,
        channel: str = "",
        gripper_assist_torque: float = 0.04,
        gripper_assist_kd: float = 0.001,
        gripper_assist_velocity_threshold: float = 0.02,
        gripper_assist_velocity_full: float = 0.22,
        gripper_assist_speed_limit: float = 0.8,
        gripper_assist_breakaway_fraction: float = 0.30,
    ) -> None:
        self._sdk_root = self._ensure_rebot_sdk_in_syspath()

        from reBotArm_control_py.actuator import RebotArm
        from reBotArm_control_py.actuator.rebotarm import FEEDBACK_TIMEOUT_S
        from .dm_position import DmPositionController
        from reBotArm_control_py.kinematics import load_robot_model
        from reBotArm_control_py.dynamics import compute_generalized_gravity

        self._feedback_timeout = FEEDBACK_TIMEOUT_S
        requested_cfg_path = Path(arm_cfg).expanduser() if arm_cfg else None
        model_config = self._resolve_hw_cfg(
            requested_cfg_path if requested_cfg_path else self.default_arm_cfg(),
            channel,
        )
        # The SDK otherwise defaults to the URDF in its own checkout, which
        # can differ from the ROS description used by RViz, MoveIt and Web.
        from .hardware_config import _sync_sdk_robot_model_config

        urdf = model_config["urdf_path"]
        _sync_sdk_robot_model_config(model_config)
        # SDK construction reads YAML immediately. Keep test and real bus
        # configurations separate even if their controllers start concurrently.
        with NamedTemporaryFile(mode="w", suffix=".yaml", encoding="utf-8") as cfg:
            yaml.safe_dump(model_config, cfg, sort_keys=False)
            cfg.flush()
            self._arm = RebotArm(hw_yaml=cfg.name)
        self._gc_model = load_robot_model(str(urdf))
        self._gc_data = self._gc_model.createData()
        self._gc_compute_generalized_gravity = compute_generalized_gravity
        self._load_gravity_compensation_config(
            model_config,
            requested_cfg_path=requested_cfg_path,
        )

        self._gripper_cfg_path = (
            Path(gripper_cfg).expanduser() if gripper_cfg else self.default_gripper_cfg()
        )
        self._gripper_cfg = None
        self._gripper_mot = None
        self._gripper_ctrl = None
        self._gripper_target_angle = 0.0
        self._gripper_target_effort = _G_DEFAULT_FORCE
        self._gripper_active = False
        self._gripper_pos = 0.0
        self._gripper_vel = 0.0
        self._gripper_torque = 0.0
        self._gripper_loop_stop = threading.Event()
        self._gripper_loop_thread: threading.Thread | None = None
        self._gripper_loop_running = False
        self._gripper_lock = threading.Lock()
        self._gripper_manual_free = False
        self._gripper_assist_active = False
        self._gripper_assist_velocity = 0.0
        self._gripper_assist_torque = float(np.clip(
            gripper_assist_torque, 0.0, _G_ASSIST_TORQUE_MAX
        ))
        self._gripper_assist_kd = float(np.clip(gripper_assist_kd, 0.0, 0.2))
        self._gripper_assist_velocity_threshold = float(np.clip(
            gripper_assist_velocity_threshold, 0.02, 0.5
        ))
        self._gripper_assist_velocity_full = float(max(
            self._gripper_assist_velocity_threshold + 0.02,
            min(gripper_assist_velocity_full, 1.0),
        ))
        self._gripper_assist_speed_limit = float(np.clip(
            gripper_assist_speed_limit,
            self._gripper_assist_velocity_full,
            _G_ASSIST_SPEED_MAX,
        ))
        self._gripper_assist_breakaway_fraction = float(np.clip(
            gripper_assist_breakaway_fraction,
            0.0,
            0.5,
        ))

        self._endpos_ctrl = DmPositionController(self._arm, arm_control_mode="posvel")
        # Wrapper manages gripper via its own safety loop; stop the SDK
        # control-loop callback from also sending gripper MIT commands.
        self._endpos_ctrl._has_gripper = False
        self._connected = False
        self._enabled = False
        self.command_lock = threading.RLock()
        self._state_machine = "IDLE"
        self._error_codes: list[str] = []
        self._gravity_lock = threading.RLock()
        self._hold_sent = threading.Event()
        self._gravity_window = None
        self._gravity_reports = deque(maxlen=8)
        self._mit_hold = False
        self._gravity_comp_active = False
        self._gravity_comp_q_target: np.ndarray | None = None
        self._gravity_comp_q_last: np.ndarray | None = None
        self._gravity_comp_transition_q_hold: np.ndarray | None = None
        self._gravity_comp_transition_started_at: float | None = None
        self._gravity_comp_hold_kp: np.ndarray | None = None
        self._gravity_comp_hold_kd: np.ndarray | None = None
        self._gravity_comp_fault = ""

    def default_arm_cfg(self) -> Path:
        return self._sdk_root / "config" / "rebotarm_dm.yaml"

    def default_gripper_cfg(self) -> Path:
        return self.default_arm_cfg()

    @staticmethod
    def _workspace_root() -> Path:
        return Path(__file__).resolve().parents[3]

    @classmethod
    def _sdk_candidates(cls) -> list[Path]:
        workspace = cls._workspace_root()
        return [
            workspace / "third_party" / "reBotArm_control_py",
            workspace / "sdk" / "reBotArm_control_py",
            Path.home() / "reBotArm_control_py",
            Path.home() / "seeed" / "cameraws" / "sdk" / "reBotArm_control_py",
        ]

    @classmethod
    def _ensure_rebot_sdk_in_syspath(cls) -> Path:
        for root in cls._sdk_candidates():
            if (root / "reBotArm_control_py").is_dir():
                root_str = str(root)
                if root_str not in sys.path:
                    sys.path.insert(0, root_str)
                return root
        candidates = "\n".join(f"  - {path}" for path in cls._sdk_candidates())
        raise FileNotFoundError(
            "Cannot find reBotArm_control_py. Clone it into one of:\n"
            f"{candidates}"
        )

    @staticmethod
    def _resolve_hw_cfg(cfg_path: Path, channel: str) -> dict:
        """Resolve hw config; fall back to SDK DM config for legacy
        (group-less) files, and optionally override the channel."""
        data = None
        try:
            with open(cfg_path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f)
        except (FileNotFoundError, OSError):
            pass
        if not data or "groups" not in data:
            for root in HardwareManager._sdk_candidates():
                dm = root / "config" / "rebotarm_dm.yaml"
                if dm.exists():
                    cfg_path = dm
                    with open(cfg_path, "r", encoding="utf-8") as f:
                        data = yaml.safe_load(f)
                    break
        from .hardware_config import _default_hardware_config_path

        if not data or "groups" not in data:
            raise FileNotFoundError("Missing SDK DM joint groups in config/rebotarm_dm.yaml")
        if channel:
            data["channel"] = channel
        # RebotArmEndPose takes its geometry from the arm instance, not the
        # global SDK cache. Both paths must resolve to the same DM description.
        urdf = _default_hardware_config_path().parents[1] / "description/urdf/ReBot_Arm_DM.urdf"
        data.update(urdf_path=str(urdf), end_effector_frame="end_link")
        return data

    @staticmethod
    def _config_vector(value, size: int, label: str, default: float) -> np.ndarray:
        if value is None:
            return np.full(size, float(default), dtype=np.float64)
        if isinstance(value, (int, float)):
            return np.full(size, float(value), dtype=np.float64)
        values = np.asarray(value, dtype=np.float64).reshape(-1)
        if values.size == 1:
            return np.full(size, float(values[0]), dtype=np.float64)
        if values.size != size:
            raise ValueError(f"{label} must be a scalar or {size} values")
        return values.copy()

    @staticmethod
    def _read_gravity_config(path: Path | None) -> dict:
        if path is None or not path.is_file():
            return {}
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        gravity_config = data.get("gravity_compensation", {}) or {}
        if not isinstance(gravity_config, dict):
            raise ValueError("gravity_compensation must be a mapping")
        return gravity_config

    def _load_gravity_compensation_config(
        self,
        model_config: dict,
        *,
        requested_cfg_path: Path | None,
    ) -> None:
        """Load gravity settings, preferring the ROS-side config when present."""
        gravity_config = dict(model_config.get("gravity_compensation") or {})
        requested_config = self._read_gravity_config(requested_cfg_path)
        gravity_config.update(requested_config)

        n = self._arm.arm.num_joints
        self._gc_kp = self._config_vector(
            gravity_config.get("kp"),
            n,
            "gravity_compensation.kp",
            _GC_DEFAULT_KP,
        )
        self._gc_kd = self._config_vector(
            gravity_config.get("kd"),
            n,
            "gravity_compensation.kd",
            _GC_DEFAULT_KD,
        )
        self._gc_tau_scale = self._config_vector(
            gravity_config.get("tau_scale"),
            n,
            "gravity_compensation.tau_scale",
            _GC_DEFAULT_TAU_SCALE,
        )
        self._gc_joint_direction = self._config_vector(
            gravity_config.get("joint_direction"),
            n,
            "gravity_compensation.joint_direction",
            _GC_DEFAULT_JOINT_DIRECTION,
        )
        self._gc_torque_limit = self._config_vector(
            gravity_config.get("torque_limit"),
            n,
            "gravity_compensation.torque_limit",
            _GC_DEFAULT_TORQUE_LIMIT,
        )
        self._gc_transition_duration = max(
            float(
                gravity_config.get(
                    "transition_duration",
                    _GC_DEFAULT_TRANSITION_DURATION,
                )
            ),
            0.0,
        )

        if np.any(self._gc_kp < 0.0) or np.any(self._gc_kd < 0.0):
            raise ValueError("gravity compensation kp/kd must be non-negative")
        if np.any(self._gc_tau_scale < 0.0):
            raise ValueError("gravity compensation tau_scale must be non-negative")
        if np.any(self._gc_torque_limit < 0.0):
            raise ValueError("gravity compensation torque_limit must be non-negative")
        if not np.all(np.isin(self._gc_joint_direction, (-1.0, 1.0))):
            raise ValueError("gravity compensation joint_direction values must be +1 or -1")

    @property
    def arm(self):
        return self._arm

    @property
    def endpos_ctrl(self):
        return self._endpos_ctrl

    @property
    def joint_names(self) -> list[str]:
        return list(self._arm.arm.joint_names)

    @property
    def mode(self) -> str:
        return str(self._arm.arm.mode)

    @property
    def enabled(self) -> bool:
        return self._enabled and not self._arm.temperature_stop_reason and not self._endpos_ctrl._fault

    @property
    def control_loop_active(self) -> bool:
        return bool(self._arm.control_loop_active)

    @property
    def has_gripper(self) -> bool:
        return self._arm.has_gripper

    @property
    def state_machine(self) -> str:
        return self._state_machine

    @property
    def error_codes(self) -> list[str]:
        codes = list(self._error_codes)
        ctrl = self._endpos_ctrl
        for error in (ctrl.stream_error, ctrl._fault, self._arm.temperature_stop_reason,
                      self._arm.control_loop_error):
            if error:
                codes.append(str(error))
        return codes

    def set_state_machine(self, state: str) -> None:
        if state not in ("IDLE", "TRAJ_RUNNING", "LOWLEVEL_STREAMING", "GRAVITY_COMP", "SAFE_HOMING"):
            raise ValueError(f"unsupported state machine value: {state}")
        self._state_machine = state

    def begin_trajectory(self) -> None:
        with self.command_lock:
            if self.state_machine not in ("IDLE", "LOWLEVEL_STREAMING"):
                raise RuntimeError(f"cannot start trajectory during {self.state_machine}")
            self.set_state_machine("TRAJ_RUNNING")

    def verify_home(self, tolerance: float = 0.03) -> None:
        # Some SDK versions return normally on a home timeout.
        measured = np.asarray(self._arm.arm.read_hold_positions(require_enabled=True))
        if (measured.shape != (self._arm.arm.num_joints,) or not np.isfinite(measured).all()
                or np.max(np.abs(measured)) > tolerance):
            raise RuntimeError("safe_home not confirmed by joint feedback")

    def connect(self) -> None:
        if self._connected:
            return
        self._endpos_ctrl._prepare_geometry()
        self._arm.connect()
        self._patch_arm_bus_lock()
        self._start_pos_vel_loop(cold_start=True)
        try:
            self.init_gripper()
        except Exception:
            self._endpos_ctrl.end(home=False)
            self._enabled = False
            raise
        self._connected = True

    def shutdown(self) -> None:
        if not self._connected:
            return
        try:
            self._stop_gripper_loop()
            if self._gravity_comp_active or self._mit_hold:
                self._return_to_position_control()
            if self._endpos_ctrl._running:
                self._endpos_ctrl.end()
            else:
                self._arm.disconnect()
        finally:
            self._connected = False
            self._enabled = False

    def get_joint_state(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        pos, vel, torq = self._arm.get_state()
        n = self._arm.arm.num_joints
        return pos[:n], vel[:n], torq[:n]

    def hold_current_position(self) -> np.ndarray:
        return self._endpos_ctrl.hold_measured()

    def enable(self) -> None:
        from motorbridge import Mode

        if self._gravity_comp_active:
            raise RuntimeError("Stop gravity compensation before enabling position control")
        if self._mit_hold:
            return  # The MIT writer already owns all six enabled drives.
        if not self.control_loop_active and (self.mode == "pos_vel" or self._endpos_ctrl._fault
                                             or not self._enabled):
            self._start_pos_vel_loop()
        else:
            self._arm.arm.enable()
        if self._gripper_mot is not None:
            self._gripper_mot.ensure_mode(Mode.POS_VEL, 1000)
        self._enabled = True
        self.set_state_machine("IDLE")

    def disable(self) -> None:
        # Never switch or re-enable drives on the way to disable.
        self._stop_control_loop()
        self._gravity_comp_active = self._mit_hold = False
        self._clear_gravity_compensation_state(keep_fault=True)
        with self._gripper_lock:
            self._gripper_active = self._gripper_assist_active = False
        self._arm.arm.disable()
        self._enabled = False
        self.set_state_machine("IDLE")

    def set_mode(self, mode: str) -> bool:
        mode = mode.strip().lower()
        if mode not in ("mit", "pos_vel", "vel"):
            raise ValueError(f"unsupported mode: {mode}")
        if mode != "pos_vel":
            self._endpos_ctrl.require_motion()
        if self._gravity_comp_active or self._mit_hold:
            self._return_to_position_control()

        if mode == self.mode:
            if mode == "pos_vel" and self._enabled:
                if self.control_loop_active:
                    self.hold_current_position()
                else:
                    self._start_pos_vel_loop()
            self.set_state_machine("IDLE")
            return True

        self._stop_control_loop()
        if mode == "mit":
            ok = self._arm.arm.mode_mit()
        elif mode == "pos_vel":
            if self._enabled:
                self._start_pos_vel_loop()
                ok = True
            else:
                ok = self._arm.arm.mode_pos_vel()
        else:
            ok = self._arm.arm.mode_vel()
        self.set_state_machine("IDLE")
        return bool(ok)

    def set_zero(self, joint_name: str = "") -> bool:
        if self._gravity_comp_active or self._mit_hold:
            self._return_to_position_control()
        self._stop_control_loop()
        if joint_name:
            mot = self._arm._motor_map.get(joint_name)
            if mot is None:
                raise KeyError(f"unknown joint: {joint_name}")
            try:
                mot.set_zero_position()
                ok = True
            except Exception:
                ok = False
        else:
            self._arm.set_zero()
            ok = True
        self._enabled = False
        self.set_state_machine("IDLE")
        return bool(ok)

    def ensure_pos_vel_control(self) -> None:
        with self.command_lock:
            if not self.enabled:
                raise RuntimeError(self._endpos_ctrl._fault or self._arm.temperature_stop_reason
                                   or "DM arm disabled; enable explicitly before motion")
            if self._mit_hold:
                self._return_to_position_control()
            elif self.mode != "pos_vel":
                if self._gravity_comp_active:
                    raise RuntimeError("Stop gravity compensation before motion")
                self._stop_control_loop()
                self._start_pos_vel_loop()
            elif not self.control_loop_active:
                raise RuntimeError("DM position servo stopped; enable explicitly before motion")
            else:
                self.hold_current_position()

    def safe_home(self, max_vel: float = 0.5) -> None:
        """Home the arm joints while preserving the current gripper target.

        The gripper has an independent control loop. Callers that want it
        closed must issue an explicit gripper command after the arm is home.
        """
        self._endpos_ctrl.require_motion()
        self._endpos_ctrl.safe_home(max_vel=max_vel)
        if self.state_machine != "SAFE_HOMING":
            self.set_state_machine("IDLE")

    def send_joint_motor_cmd(self, joint_name: str, cmd) -> None:
        if joint_name not in self._arm._motor_map:
            raise KeyError(f"unknown joint: {joint_name}")

        mot = self._arm._motor_map[joint_name]
        jc = next(j for j in self._arm._all_joints if j.name == joint_name)
        state = mot.get_state()

        pos = float(cmd.pos) if cmd.use_pos else float(state.pos if state is not None else 0.0)
        vel = float(cmd.vel) if cmd.use_vel else float(state.vel if state is not None else 0.0)
        kp = float(cmd.kp) if cmd.use_kp else float(jc.kp)
        kd = float(cmd.kd) if cmd.use_kd else float(jc.kd)
        tau = float(cmd.tau) if cmd.use_tau else 0.0
        vlim = float(cmd.vlim) if cmd.use_vlim else float(jc.vlim)

        if self._mit_hold:
            if int(cmd.mode) != 1 or not cmd.use_pos or not np.isfinite(pos):
                raise RuntimeError("MIT hold requires a finite position request")
            self._return_to_position_control()
        if int(cmd.mode) == 1:
            if not self._enabled or self.mode != "pos_vel" or not self.control_loop_active:
                raise RuntimeError("DM position control is inactive")
            if not cmd.use_pos and state is None:
                raise RuntimeError(f"{joint_name}: missing feedback")
            idx = self.joint_names.index(joint_name)
            self._endpos_ctrl.set_ros_target(pos, index=idx, speed=vlim)
            self.set_state_machine("LOWLEVEL_STREAMING")
            return

        self._endpos_ctrl.require_motion()
        if int(cmd.mode) == 0:
            mot.send_mit(pos, vel, kp, kd, tau)
        elif int(cmd.mode) == 2:
            if not hasattr(mot, "send_vel"):
                raise RuntimeError(f"{joint_name} does not support send_vel")
            mot.send_vel(vel)
        else:
            raise ValueError(f"unsupported JointMotorCmd mode: {cmd.mode}")
        self.set_state_machine("LOWLEVEL_STREAMING")

    def start_gravity_compensation(self) -> np.ndarray | None:
        if self._gravity_comp_active:
            if not self.control_loop_active:
                raise RuntimeError("gravity control loop stopped")
            return None
        if self._mit_hold:
            return self._resume_guidance()
        paused = False
        try:
            if not self._enabled or not self.control_loop_active or self.mode != "pos_vel":
                raise RuntimeError("enable POS_VEL control before starting gravity compensation")
            self._endpos_ctrl.require_motion()
            if self._endpos_ctrl.is_moving():
                raise RuntimeError("wait for the arm to finish moving")
            group = self._arm.arm
            # Validate the model and the measured position before releasing the
            # current servo. Missing replies must never become zero setpoints.
            q_hold = group.read_hold_positions(require_enabled=True)
            self._gravity_torque(q_hold)
            self._gravity_comp_hold_kp = group._mit_kp.copy()
            self._gravity_comp_hold_kd = group._mit_kd.copy()
            self._stop_control_loop()
            paused = True
            # The running POS_VEL writer already produced coherent feedback.
            # Do not spend six sequential status round trips with it paused.
            q_hold, _ = group.read_motion_feedback(max_age=self._feedback_timeout)
            q_hold = self._endpos_ctrl._takeover_measurement(q_hold).copy()
            self._gravity_comp_q_target = q_hold.copy()
            self._gravity_comp_q_last = q_hold.copy()
            self._gravity_comp_transition_q_hold = q_hold.copy()
            self._watch_switch("enter MIT", q_hold)
            self._enter_gravity_compensation_mode(
                q_hold, self._gravity_torque(q_hold),
                self._gravity_comp_hold_kp, self._gravity_comp_hold_kd,
            )
            self._gravity_comp_active = True
            # Keep the initial gravity-supported hold while J7 changes mode.
            # Start the compliance ramp only after the periodic writer is live.
            self._gravity_comp_transition_started_at = None
            self._gravity_comp_tick(self._arm, 1.0 / float(self._arm._rate))
            delta = self._gravity_comp_q_last - q_hold
            self._arm.start_control_loop(self._gravity_comp_tick_guarded, rate=self._arm._rate)
            self.start_gripper_assist()
            if not self._gravity_comp_active or not self.control_loop_active:
                raise RuntimeError(self._gravity_comp_fault or "Gravity writer stopped")
            self._gravity_comp_transition_started_at = time.perf_counter()
            self._gravity_comp_fault = ""
            self._error_codes = [
                code for code in self._error_codes if not code.startswith("GRAVITY_COMP_FAULT:")
            ]
            self.set_state_machine("GRAVITY_COMP")
            return delta
        except Exception as exc:
            self._gravity_comp_active = False
            if paused and self.control_loop_active:
                self._stop_control_loop()
            self._gravity_comp_fault = f"{type(exc).__name__}: {exc}"
            self._clear_gravity_compensation_state(keep_fault=True)
            if paused:
                # A mode change may have failed part way through the six axes.
                # Restart the SDK servo from new measurements, never an old goal.
                self.set_state_machine("IDLE")
                try:
                    self._restore_position_control()
                except Exception as recovery:
                    self._gravity_comp_fault += f"; recovery failed: {recovery}"
                else:
                    self._gravity_comp_fault += "; restored POS_VEL"
            self._error_codes = [f"GRAVITY_COMP_FAULT: {self._gravity_comp_fault}"]
            raise RuntimeError(self._gravity_comp_fault) from exc

    def _restore_position_control(self) -> None:
        if self._arm.temperature_stop_reason:
            raise RuntimeError(self._arm.temperature_stop_reason)
        if self._enabled:
            if self.mode == "mit":
                self._endpos_ctrl.resume_from_gravity(self._gravity_torque)
            else:
                self._start_pos_vel_loop()
        self.hold_gripper_current()

    def stop_gravity_compensation(self) -> np.ndarray | None:
        if not self._gravity_comp_active:
            if self._mit_hold and self.state_machine == "GRAVITY_COMP":
                # A previous stop may still owe a writer or gripper confirmation.
                self._confirm_gravity_stop()
                return None
            if self.enabled and self._gripper_assist_active:
                self.hold_gripper_current()
            return None
        # Keep a single MIT writer alive. A stop latches the last measured
        # posture, not the original entry position or a stale slider target.
        with self._gravity_lock:
            if not self._gravity_comp_active or not self.control_loop_active:
                raise RuntimeError("Gravity writer stopped before hold")
            q = self._read_gravity_comp_positions()
            self._endpos_ctrl.begin_mit_hold(q)
            self._gravity_comp_transition_q_hold = q.copy()
            self._gravity_comp_q_target = q.copy()
            self._gravity_comp_transition_started_at = None
            self._watch_switch("hold", q)
            self._hold_sent.clear()
            self._mit_hold = True
            self._gravity_comp_active = False
        self._confirm_gravity_stop()
        return self._gravity_comp_q_last - q

    def _confirm_gravity_stop(self) -> None:
        # The gripper shares the serial link. Let the writer confirm a full
        # hold packet before a gripper mode acknowledgement can block it.
        if not self._hold_sent.wait(self._feedback_timeout) or not self._mit_hold:
            raise RuntimeError(self._gravity_comp_fault or "MIT hold was not confirmed")
        self.hold_gripper_current()
        if not self._mit_hold or not self.enabled or not self.control_loop_active:
            raise RuntimeError(self._gravity_comp_fault or "MIT hold interrupted during gravity stop")
        self.set_state_machine("IDLE")

    def _resume_guidance(self) -> np.ndarray:
        # J7 can take time to reconfigure. Keep the six-axis hold throughout.
        if not self.enabled or not self.control_loop_active or self.mode != "mit":
            raise RuntimeError("MIT hold is not running")
        before = self._gravity_comp_q_last.copy()
        self.start_gripper_assist()
        with self._gravity_lock:
            if not self._mit_hold or not self.control_loop_active:
                raise RuntimeError("MIT hold stopped before gravity restart")
            # Keep the existing hold target for the first frame. Only fade
            # stiffness and damping; do not switch or re-enable any arm joint.
            self._watch_switch("resume MIT", before)
            self._gravity_comp_transition_started_at = time.perf_counter()
            self._gravity_comp_active = True
            self._mit_hold = False
            self.set_state_machine("GRAVITY_COMP")
            return self._gravity_comp_q_last - before

    def _return_to_position_control(self) -> None:
        if not (self._mit_hold or self._gravity_comp_active):
            return
        try:
            # A gravity tick owns this lock through its last send_mit. Finish
            # that write before SDK cancellation and make later ticks no-ops.
            # Release the lock before joining a possibly waiting callback.
            with self._gravity_lock:
                self._mit_hold = self._gravity_comp_active = False
            self._stop_control_loop()
            if not self.enabled:
                raise RuntimeError(self._endpos_ctrl._fault or self._gravity_comp_fault
                                   or "Drive disabled during takeover")
            self._endpos_ctrl.resume_from_gravity(self._gravity_torque)
        except Exception as exc:
            self._enabled = False
            with self._gripper_lock:
                self._gripper_assist_active = self._gripper_active = False
                self._gripper_assist_velocity = 0.0
            self._gravity_comp_fault = f"POS_VEL takeover failed: {exc}"
            self._error_codes = [f"GRAVITY_COMP_FAULT: {self._gravity_comp_fault}"]
            raise
        finally:
            self._mit_hold = self._gravity_comp_active = False
            self._clear_gravity_compensation_state(keep_fault=True)
            if self.state_machine == "GRAVITY_COMP":
                self.set_state_machine("IDLE")
        self.hold_gripper_current()

    def _clear_gravity_compensation_state(self, *, keep_fault: bool = False) -> None:
        self._gravity_comp_q_target = None
        self._gravity_comp_q_last = None
        self._gravity_comp_transition_q_hold = None
        self._gravity_comp_transition_started_at = None
        self._gravity_comp_hold_kp = None
        self._gravity_comp_hold_kd = None
        if not keep_fault:
            self._gravity_comp_fault = ""

    def gravity_compensation_active(self) -> bool:
        return self._gravity_comp_active and self.control_loop_active and not self._arm.temperature_stop_reason

    def gravity_compensation_target(self) -> np.ndarray | None:
        if not self.gravity_compensation_active() or self._gravity_comp_q_target is None:
            return None
        return self._gravity_comp_q_target.copy()

    def gravity_compensation_fault(self) -> str:
        if self._gravity_comp_active and not self.control_loop_active:
            return str(self._arm.temperature_stop_reason or self._arm.control_loop_error
                       or "gravity control loop stopped")
        return self._gravity_comp_fault

    def _read_gravity_comp_positions(self) -> np.ndarray:
        q, _ = self._arm.arm.read_motion_feedback(max_age=self._feedback_timeout)
        self._gravity_comp_q_last = q.copy()
        return q

    def _gravity_torque(self, q: np.ndarray) -> np.ndarray:
        from reBotArm_control_py.kinematics import pad_q_for_model

        q_for_model = q * self._gc_joint_direction
        q_padded = pad_q_for_model(self._gc_model, q_for_model, len(q))
        tau_g = self._gc_compute_generalized_gravity(
            self._gc_model,
            q_padded,
            self._gc_data,
        )
        tau_motor = (
            np.asarray(tau_g[: len(q)], dtype=np.float64)
            * self._gc_joint_direction
            * self._gc_tau_scale
        )
        limits = np.where(self._gc_torque_limit > 0.0, self._gc_torque_limit, np.inf)
        if tau_motor.shape != q.shape or not np.isfinite(tau_motor).all():
            raise ValueError("invalid gravity torque")
        return np.clip(tau_motor, -limits, limits)

    def _enter_gravity_compensation_mode(
        self,
        q_hold: np.ndarray,
        tau_g: np.ndarray,
        kp: np.ndarray,
        kd: np.ndarray,
    ) -> None:
        """Enter MIT one joint at a time while holding the measured pose.

        ``JointGroup.mode_mit`` switches every motor before the first MIT
        command is sent. During that gap a newly switched motor can briefly
        use its default zero target. Send a hold command immediately after
        switching each motor so the arm never sees that uncommanded window.
        """
        from motorbridge import Mode

        group = self._arm.arm

        def hold_axis(i):
            motor = self._arm._motor_map[group.joint_names[i]]
            motor.send_mit(float(q_hold[i]), 0.0, float(kp[i]), float(kd[i]), float(tau_g[i]))

        last_refresh = time.perf_counter()
        for index, joint in enumerate(group._jcfgs):
            motor = self._arm._motor_map[joint.name]
            bus = self._arm._ctrl_map[joint.vendor]
            with group._command(), bus._bus_lock:
                motor.ensure_mode(Mode.MIT, 1000)
                hold_axis(index)
                # A mode acknowledgement can cost multiple servo cycles.
                # Keep earlier axes fed while later drives are switching.
                if time.perf_counter() - last_refresh >= 1.0 / self._arm._rate:
                    for earlier in range(index):
                        hold_axis(earlier)
                    last_refresh = time.perf_counter()
        # The first synchronous tick checks IDs, age, faults and enable state
        # directly from the replies, without another six blocking requests.
        group._mode = "mit"

    def _gravity_transition_blend(self) -> float:
        if self._gc_transition_duration <= 0.0:
            return 1.0
        started_at = self._gravity_comp_transition_started_at
        if started_at is None:
            return 0.0
        ratio = float(
            np.clip(
                (time.perf_counter() - started_at) / self._gc_transition_duration,
                0.0,
                1.0,
            )
        )
        return ratio * ratio * (3.0 - 2.0 * ratio)

    def _watch_switch(self, phase, origin):
        self._gravity_window = (phase, time.perf_counter(), origin.copy(), np.zeros_like(origin))

    def _observe_switch(self, q):
        if self._gravity_window is None:
            return
        phase, start, origin, peak = self._gravity_window
        delta = q - origin
        np.copyto(peak, delta, where=np.abs(delta) > np.abs(peak))
        elapsed = time.perf_counter() - start
        if elapsed >= .25:
            self._gravity_reports.append((phase, elapsed, peak, delta))
            self._gravity_window = None

    def next_gravity_report(self):
        # Keep formatting and ROS logging off the motor writer.
        try:
            return self._gravity_reports.popleft()
        except IndexError:
            return None

    def _gravity_comp_tick(self, arm, dt: float) -> None:
        if not (self._gravity_comp_active or self._mit_hold) or self._gravity_comp_q_target is None:
            return

        q = self._read_gravity_comp_positions()
        if self._mit_hold:
            self._endpos_ctrl.check_mit_hold(q, arm.arm.motion_feedback_velocity, dt)
        tau_g = self._gravity_torque(q)
        blend = 0.0 if self._mit_hold else self._gravity_transition_blend()
        q_hold = self._gravity_comp_transition_q_hold
        hold_kp = self._gravity_comp_hold_kp
        hold_kd = self._gravity_comp_hold_kd
        if q_hold is None or hold_kp is None or hold_kd is None:
            q_target = q.copy()
            kp = self._gc_kp
            kd = self._gc_kd
        else:
            q_target = q_hold + blend * (q - q_hold)
            kp = hold_kp + blend * (self._gc_kp - hold_kp)
            kd = hold_kd + blend * (self._gc_kd - hold_kd)
            if blend >= 1.0:
                self._gravity_comp_transition_q_hold = None

        # In gravity-compensation mode the position target follows the measured
        # pose. The low MIT gains provide damping/compliance without pulling the
        # arm back toward a stale lock target.
        self._gravity_comp_q_target = q_target.copy()

        arm.arm.send_mit(
            pos=q_target,
            vel=np.zeros(arm.arm.num_joints),
            kp=kp,
            kd=kd,
            tau=tau_g,
            strict=True,
        )
        if self._mit_hold:
            self._hold_sent.set()
        self._observe_switch(q)

    def _gravity_comp_tick_guarded(self, arm, dt: float) -> None:
        with self._gravity_lock:
            try:
                self._gravity_comp_tick(arm, dt)
                return
            except Exception as exc:
                if self._mit_hold:
                    self._mit_hold = False
                    self._enabled = False
                    self._gravity_comp_fault = str(exc)
                    self._endpos_ctrl._stop_fault(exc)
                    return
                if not self._gravity_comp_active:
                    return
                fault = f"{type(exc).__name__}: {exc}"
            self._gravity_comp_fault = fault
            self._error_codes = [f"GRAVITY_COMP_FAULT: {fault}"]
            self._gravity_comp_active = False
            # Stop from the SDK callback without joining it. Recovery runs
            # after the writer exits, serialized against other mode changes.
            arm.stop_control_loop()
            threading.Thread(
                target=self._recover_from_gravity_compensation_fault,
                name="rebotarm-gravity-recovery",
                daemon=True,
            ).start()

    def _recover_from_gravity_compensation_fault(self) -> None:
        with self.command_lock:
            if self.state_machine != "GRAVITY_COMP":
                return
            self._clear_gravity_compensation_state(keep_fault=True)
            try:
                self._stop_control_loop()
                self._restore_position_control()
            except Exception as exc:
                self._gravity_comp_fault += f"; POS_VEL recovery failed: {exc}"
                self._error_codes = [f"GRAVITY_COMP_FAULT: {self._gravity_comp_fault}"]
            finally:
                self.set_state_machine("IDLE")

    def current_pose(self):
        from reBotArm_control_py.kinematics import compute_fk, pad_q_for_model

        q, _, _ = self.get_joint_state()
        q = pad_q_for_model(self._endpos_ctrl._model, q, len(q))
        position, rotation, _ = compute_fk(self._endpos_ctrl._model, q)
        return fk_to_pose(position, rotation)

    def get_joint_status_codes(self) -> list[int]:
        codes: list[int] = []
        for name in self.joint_names:
            try:
                st = self._arm._motor_map[name].get_state()
                codes.append(int(st.status_code if st is not None else 0))
            except Exception:
                codes.append(0)
        return codes

    def init_gripper(self, cfg_path: str = "") -> None:
        from motorbridge import Mode

        gripper_jc = next(
            (j for j in self._arm._all_joints if j.name == "gripper"), None
        )
        if gripper_jc is None:
            return
        self._gripper_cfg = gripper_jc
        self._gripper_mot = self._arm._motor_map.get("gripper")
        self._gripper_ctrl = self._arm._ctrl_map.get(gripper_jc.vendor)
        if self._gripper_mot is None or self._gripper_ctrl is None:
            return

        self._patch_controller_bus(self._gripper_ctrl)
        self._wrap_motor_bus(self._gripper_mot, self._gripper_ctrl._bus_lock)

        self._gripper_mot.ensure_mode(Mode.POS_VEL, 1000)
        self._arm.gripper.enable(strict=True)
        self._start_gripper_loop()

    def set_gripper_target(self, position_m: float, max_effort: float = 0.0) -> None:
        if self.state_machine == "SAFE_HOMING":
            raise RuntimeError("gripper commands blocked during safe_home")
        if self._gripper_mot is None:
            raise RuntimeError("gripper is not initialized")
        if self._gripper_manual_free or self._gripper_assist_active:
            from motorbridge import Mode

            self._gripper_mot.enable()
            self._gripper_mot.ensure_mode(Mode.POS_VEL, 1000)
            self._gripper_manual_free = False
            self._gripper_assist_active = False
        distance = float(np.clip(position_m, 0.0, _G_MAX_DIST_M))
        target = max((distance / _G_MAX_DIST_M) * _G_ANGLE_OPEN, _G_OPEN_SOFT_LIMIT)
        effort = _G_DEFAULT_FORCE if max_effort <= 0.0 else float(max_effort)
        with self._gripper_lock:
            self._gripper_target_angle = target
            self._gripper_target_effort = float(np.clip(effort, 0.05, _G_TAU_MAX))
            self._gripper_active = True
        vlim = float(self._gripper_cfg.vlim) if self._gripper_cfg is not None else 3.0
        try:
            self._gripper_mot.send_pos_vel(target, vlim)
        except Exception:
            pass

    def wait_gripper_target(self, timeout: float = 3.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._gripper_lock:
                target = self._gripper_target_angle
            if abs(self._gripper_pos - target) < _G_ARRIVE_TOL:
                return True
            time.sleep(0.02)
        return False

    def set_gripper_position(self, position_m: float, max_effort: float = 0.0) -> tuple[bool, float]:
        self.set_gripper_target(position_m, max_effort)
        reached = self.wait_gripper_target()
        return reached, self.gripper_position_m()

    def get_gripper_state(self) -> tuple[float, float, float, int]:
        status = 0
        if self._gripper_mot is not None:
            try:
                st = self._gripper_mot.get_state()
                if st is not None:
                    status = int(st.status_code)
            except Exception:
                status = 0
        return self._gripper_pos, self._gripper_vel, self._gripper_torque, status

    def gripper_position_m(self) -> float:
        distance = (self._gripper_pos / _G_ANGLE_OPEN) * _G_MAX_DIST_M
        return float(np.clip(distance, 0.0, _G_MAX_DIST_M))

    def gripper_velocity_m(self) -> float:
        return float(self._gripper_vel * (_G_MAX_DIST_M / _G_ANGLE_OPEN))

    def gripper_reached_target(self) -> bool:
        with self._gripper_lock:
            if not self._gripper_active:
                return True
            target = self._gripper_target_angle
        return abs(self._gripper_pos - target) < _G_ARRIVE_TOL

    def release_gripper_for_manual(self) -> None:
        """Disable only the gripper motor so the fingers can be moved by hand."""
        if getattr(self, "_gripper_mot", None) is None:
            return
        if (
            getattr(self, "_gripper_manual_free", False)
            and not getattr(self, "_gripper_assist_active", False)
        ):
            return
        self._gripper_tick()
        with self._gripper_lock:
            self._gripper_active = False
            self._gripper_assist_active = False
            self._gripper_assist_velocity = 0.0
        self._gripper_mot.disable()
        self._gripper_manual_free = True

    def hold_gripper_current(self) -> None:
        """Re-enable the gripper and hold its measured position without a jump."""
        if getattr(self, "_gripper_mot", None) is None:
            return
        if not (
            getattr(self, "_gripper_manual_free", False)
            or getattr(self, "_gripper_assist_active", False)
        ):
            return
        from motorbridge import Mode

        self._gripper_tick()
        current = float(np.clip(
            self._gripper_pos,
            min(0.0, _G_ANGLE_OPEN),
            max(0.0, _G_ANGLE_OPEN),
        ))
        self._gripper_mot.enable()
        self._gripper_mot.ensure_mode(Mode.POS_VEL, 1000)
        vlim = float(self._gripper_cfg.vlim) if self._gripper_cfg is not None else 3.0
        self._gripper_mot.send_pos_vel(current, vlim)
        with self._gripper_lock:
            self._gripper_target_angle = current
            self._gripper_active = True
            self._gripper_assist_active = False
            self._gripper_assist_velocity = 0.0
        self._gripper_manual_free = False

    def gripper_manual_free(self) -> bool:
        return bool(getattr(self, "_gripper_manual_free", False))

    def start_gripper_assist(self) -> None:
        """Enable conservative motion-following torque assistance.

        Assistance is zero at rest, ramps up only after the user has already
        moved the gripper, and is removed near travel limits or at high speed.
        """
        if self._gripper_mot is None:
            raise RuntimeError("gripper is not initialized")
        from motorbridge import Mode

        self._gripper_tick()
        self._gripper_mot.enable()
        self._gripper_mot.ensure_mode(Mode.MIT, 1000)
        with self._gripper_lock:
            self._gripper_active = False
            self._gripper_manual_free = False
            self._gripper_assist_velocity = 0.0
            self._gripper_assist_active = True

    def gripper_assist_active(self) -> bool:
        return bool(getattr(self, "_gripper_assist_active", False))

    def _gripper_assist_feedforward(self, position: float, velocity: float) -> float:
        speed = abs(float(velocity))
        if speed <= self._gripper_assist_velocity_threshold:
            return 0.0
        if speed >= self._gripper_assist_speed_limit:
            return 0.0

        direction = 1.0 if velocity > 0.0 else -1.0
        if position >= -_G_ASSIST_LIMIT_MARGIN and direction > 0.0:
            return 0.0
        if position <= _G_ANGLE_OPEN + _G_ASSIST_LIMIT_MARGIN and direction < 0.0:
            return 0.0

        ramp_span = max(
            self._gripper_assist_velocity_full
            - self._gripper_assist_velocity_threshold,
            1e-6,
        )
        ramp = float(np.clip(
            (speed - self._gripper_assist_velocity_threshold) / ramp_span,
            0.0,
            1.0,
        ))
        ramp = max(ramp, self._gripper_assist_breakaway_fraction)
        return direction * self._gripper_assist_torque * ramp

    def send_gripper_motor_cmd(self, cmd) -> None:
        if self.state_machine == "SAFE_HOMING":
            raise RuntimeError("gripper commands blocked during safe_home")
        if self._gripper_mot is None or self._gripper_cfg is None:
            raise RuntimeError("gripper is not initialized")
        state = self._gripper_mot.get_state()
        pos = float(cmd.pos) if cmd.use_pos else float(state.pos if state is not None else 0.0)
        vel = float(cmd.vel) if cmd.use_vel else float(state.vel if state is not None else 0.0)
        kp = float(cmd.kp) if cmd.use_kp else float(self._gripper_cfg.kp)
        kd = float(cmd.kd) if cmd.use_kd else float(self._gripper_cfg.kd)
        tau = float(cmd.tau) if cmd.use_tau else 0.0
        vlim = float(cmd.vlim) if cmd.use_vlim else float(self._gripper_cfg.vlim)

        if int(cmd.mode) == 0:
            if self._gripper_manual_free or self._gripper_assist_active:
                from motorbridge import Mode

                self._gripper_mot.enable()
                self._gripper_mot.ensure_mode(Mode.MIT, 1000)
                self._gripper_manual_free = False
                self._gripper_assist_active = False
            self._gripper_mot.send_mit(pos, vel, kp, kd, tau)
            with self._gripper_lock:
                self._gripper_active = False
        elif int(cmd.mode) == 1:
            self.set_gripper_target(pos, tau)
        elif int(cmd.mode) == 2:
            if not hasattr(self._gripper_mot, "send_vel"):
                raise RuntimeError("gripper does not support send_vel")
            if self._gripper_manual_free or self._gripper_assist_active:
                from motorbridge import Mode

                self._gripper_mot.enable()
                self._gripper_mot.ensure_mode(Mode.VEL, 1000)
                self._gripper_manual_free = False
                self._gripper_assist_active = False
            self._gripper_mot.send_vel(vel)
            with self._gripper_lock:
                self._gripper_active = False
        else:
            raise ValueError(f"unsupported JointMotorCmd mode: {cmd.mode}")

    def _patch_arm_bus_lock(self) -> None:
        for ctrl in self._arm._ctrl_map.values():
            self._patch_controller_bus(ctrl)

        # A refused takeover closes the bus. Each retry gets new motor handles.
        for jc in self._arm._all_joints:
            mot = self._arm._motor_map[jc.name]
            ctrl = self._arm._ctrl_map[jc.vendor]
            self._wrap_motor_bus(mot, ctrl._bus_lock)

    @staticmethod
    def _patch_controller_bus(ctrl) -> None:
        if not hasattr(ctrl, "_bus_lock"):
            ctrl._bus_lock = threading.RLock()
        if hasattr(ctrl, "_bus_lock_patched"):
            return
        lock = ctrl._bus_lock

        def _wrap(fn, _lock=lock):
            def _locked(*args, **kwargs):
                with _lock:
                    return fn(*args, **kwargs)

            return _locked

        for attr in ("poll_feedback_once", "enable_all", "disable_all"):
            if hasattr(ctrl, attr):
                wrapped = _wrap(getattr(ctrl, attr))
                wrapped._rebotarm_locked = True
                setattr(ctrl, attr, wrapped)
        ctrl._bus_lock_patched = True

    @staticmethod
    def _wrap_motor_bus(mot, lock) -> None:
        def _wrap(fn, _lock=lock):
            def _locked(*args, **kwargs):
                with _lock:
                    return fn(*args, **kwargs)

            return _locked

        for attr in (
            "enable",
            "disable",
            "send_pos_vel",
            "send_mit",
            "send_vel",
            "request_feedback",
            "ensure_mode",
            "write_register_f32",
            "set_zero_position",
        ):
            if hasattr(mot, attr) and not hasattr(getattr(mot, attr), "_rebotarm_locked"):
                wrapped = _wrap(getattr(mot, attr))
                wrapped._rebotarm_locked = True
                setattr(mot, attr, wrapped)

    def _start_pos_vel_loop(self, *, cold_start: bool = False) -> None:
        if self.control_loop_active:
            raise RuntimeError("another DM control loop is still running")
        try:
            if cold_start:
                self._endpos_ctrl.start_measured_hold()
            else:
                # Re-enabling or returning from another mode is a runtime handoff.
                self._endpos_ctrl.start()
        except Exception:
            self._enabled = False
            raise
        self._enabled = True

    def _stop_control_loop(self) -> None:
        self._endpos_ctrl.pause()

    def _gripper_tick(self) -> None:
        if self._gripper_mot is None or self._gripper_ctrl is None:
            return
        try:
            self._gripper_mot.request_feedback()
            self._gripper_ctrl.poll_feedback_once()
        except Exception:
            pass
        try:
            st = self._gripper_mot.get_state()
            if st is not None:
                self._gripper_pos = float(st.pos)
                self._gripper_vel = float(st.vel)
                self._gripper_torque = float(st.torq)
        except Exception:
            pass

        with self._gripper_lock:
            assist_active = self._gripper_assist_active
            if assist_active:
                # Low-pass velocity before deciding the assist direction so
                # encoder noise cannot chatter the feed-forward torque.
                self._gripper_assist_velocity = (
                    0.70 * self._gripper_assist_velocity
                    + 0.30 * self._gripper_vel
                )
                assist_velocity = self._gripper_assist_velocity
            else:
                assist_velocity = 0.0
        if not assist_active:
            return

        feedforward = self._gripper_assist_feedforward(
            self._gripper_pos,
            assist_velocity,
        )
        try:
            self._gripper_mot.send_mit(
                self._gripper_pos,
                0.0,
                0.0,
                self._gripper_assist_kd,
                feedforward,
            )
        except Exception:
            # Fail passive: if active assistance cannot be refreshed, remove
            # torque and disable only the gripper motor.
            with self._gripper_lock:
                self._gripper_assist_active = False
                self._gripper_assist_velocity = 0.0
                self._gripper_manual_free = True
            try:
                self._gripper_mot.disable()
            except Exception:
                pass

    def _gripper_loop(self) -> None:
        dt = 1.0 / _G_CTRL_RATE
        last = time.perf_counter()
        while not self._gripper_loop_stop.is_set():
            now = time.perf_counter()
            if now - last >= dt:
                last += dt
                self._gripper_tick()
            else:
                time.sleep(1e-4)

    def _start_gripper_loop(self) -> None:
        if self._gripper_loop_running:
            return
        self._gripper_loop_stop.clear()
        self._gripper_loop_thread = threading.Thread(
            target=self._gripper_loop,
            name="rebotarm-gripper-loop",
            daemon=True,
        )
        self._gripper_loop_thread.start()
        self._gripper_loop_running = True

    def _stop_gripper_loop(self) -> None:
        if not self._gripper_loop_running:
            return
        self._gripper_loop_stop.set()
        if self._gripper_loop_thread is not None:
            self._gripper_loop_thread.join(timeout=1.0)
            self._gripper_loop_thread = None
        self._gripper_loop_running = False
