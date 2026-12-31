"""DM streaming targets for the SDK's feedback-checked POS_VEL servo."""

import time

import numpy as np

from reBotArm_control_py.actuator.rebotarm import FEEDBACK_TIMEOUT_S
from reBotArm_control_py.controllers import RebotArmEndPose
from reBotArm_control_py.trajectory.smooth import Reference
from reBotArm_control_py.trajectory.stream import ReferenceStream


class DmPositionController(RebotArmEndPose):
    """Keep a single writer for sliders, ROS trajectories and SDK plans.

    The SDK overwrites _q_target from its reference on every tick. Supply ROS
    targets at the reference step, under the SDK condition, so feedback checks,
    thermal protection and the packet writer remain in the normal SDK loop.
    """

    def start_measured_hold(self):
        """Cold start only. Arm drives are enabled separately from the gripper."""
        with self._lifecycle:
            if self._running or self.rebotarm.control_loop_active:
                raise RuntimeError("DM control loop is already running")
            if self._arm_control_mode != "posvel" or self._has_gripper:
                raise RuntimeError("Measured hold requires the DM arm-only POS_VEL writer")
            # HardwareManager.connect has prepared the planner and opened the bus.
            # There is no path or projected target to plan for an in-place hold.
            try:
                if not self._arm_group.mode_pos_vel():
                    raise RuntimeError("DM POS_VEL mode switch failed")
                self._read_initial_pose(enabled=False)
                self._arm_group.enable(strict=True)
                measured = self._read_initial_pose(enabled=True)
                self._begin_hold(measured)
            except BaseException:
                self._running = self._loop_started = False
                self.rebotarm.disconnect()
                raise

    def _begin_hold(self, measured, *, confirm_feedback=False):
        with self._changed:
            self._reset_for_takeover(measured, measured)
            self._confirm_hold = confirm_feedback
            self._fault = self.last_error = None
            self._closing = False
            self._running = True
        self.rebotarm.start_control_loop(self._loop_cb)
        self._loop_started = True
        if confirm_feedback:
            with self._changed:
                self._changed.wait_for(
                    lambda: not self._confirm_hold or self._fault,
                    timeout=2 * FEEDBACK_TIMEOUT_S,
                )
                if self._fault or self.rebotarm.temperature_stop_reason:
                    raise RuntimeError(self._fault or self.rebotarm.temperature_stop_reason)
                if self._confirm_hold or not self.rebotarm.control_loop_active:
                    raise RuntimeError("POS_VEL hold not confirmed by all six drives")

    def _after_command(self, dt):
        if not self._confirm_hold:
            return
        # The first SDK tick writes the measured pose without reading feedback.
        # Use the next tick as a baseline, then require a newer SDK-validated
        # frame on every axis and a successful hold write before releasing motion.
        self._hold_ticks += 1
        if self._hold_ticks == 1:
            return
        frames = self._arm_group._motion_frames
        if self._hold_ticks == 2:
            self._hold_sequences = {k: frames[k][0] for k in self._arm_group.joint_names}
        elif all(frames[k][0] > seq for k, seq in self._hold_sequences.items()):
            with self._changed:
                self._confirm_hold = False
                self._changed.notify_all()

    def begin_mit_hold(self, q):
        """Seed the SDK feedback guard while the POS_VEL writer is paused."""
        measured = self._takeover_measurement(q)
        self._initial_reference(measured)
        self._last_checked = self._last_q = measured.copy()
        self._previous_age = None

    def _stop_fault(self, reason):
        # Capture the cached status before the SDK disables the other axes.
        name, _, detail = str(reason).partition(": ")
        if detail == "drive fault or unexpected enable state":
            try:
                state = self.rebotarm._motor_map[name].get_state()
                phase = "POS_VEL takeover" if self._confirm_hold else self._arm_group.mode
                reason = (f"{reason} ({phase}, status={state.status_code}, "
                          f"fault={getattr(state, 'fault_code', None)})")
            except Exception:
                pass  # Diagnostics must never prevent the SDK fault stop.
        super()._stop_fault(reason)

    def check_mit_hold(self, q, velocity, dt):
        if not np.isfinite(dt) or not 0 < dt <= self._period + FEEDBACK_TIMEOUT_S:
            raise RuntimeError("MIT hold cycle timeout")
        self._last_q, _ = self._check_playback_feedback(q, velocity, dt)

    def resume_from_gravity(self, torque):
        """Exchange MIT for POS_VEL without reinitializing enabled drives."""
        from motorbridge import Mode

        with self._lifecycle:
            if self._running or self.rebotarm.control_loop_active:
                raise RuntimeError("DM control loop is already running")
            group = self._arm_group
            if group.mode != "mit" or self.rebotarm.temperature_stop_reason:
                raise RuntimeError("Cannot resume from inactive MIT control")
            try:
                # Use the last fresh feedback, never the angle at gravity start.
                q, _ = group.read_motion_feedback(max_age=FEEDBACK_TIMEOUT_S)
                hold = self._takeover_measurement(q).copy()
                self._initial_reference(hold)
                # All axes initially carry the load with gravity feedforward.
                # As each drive leaves MIT it immediately gets its position.
                tau = torque(hold)
                group.send_mit(hold, vel=np.zeros(self._n), kp=group._mit_kp,
                               kd=group._mit_kd, tau=tau, strict=True)
                motors = [self.rebotarm._motor_map[j.name] for j in group._jcfgs]
                refreshed = time.monotonic()
                for i, joint in enumerate(group._jcfgs):
                    motor = motors[i]
                    bus = self.rebotarm._ctrl_map[joint.vendor]
                    with group._command(), bus._bus_lock:
                        motor.ensure_mode(Mode.POS_VEL, 1000)
                        motor.send_pos_vel(float(hold[i]), float(self._limits[0][i]))
                        # Mode acknowledgements share the bus. Refresh the other
                        # joints in their respective modes if a tick was missed.
                        if time.monotonic() - refreshed >= self._period:
                            for j, other in enumerate(motors):
                                if j < i:
                                    other.send_pos_vel(float(hold[j]), float(self._limits[0][j]))
                                elif j > i:
                                    other.send_mit(float(hold[j]), 0., float(group._mit_kp[j]),
                                                   float(group._mit_kd[j]), float(tau[j]))
                            refreshed = time.monotonic()
                group._mode = "pos_vel"
                measured = self._read_initial_pose(enabled=True)
                if not self._guard.edge_clear(hold, measured):
                    raise RuntimeError("Unsafe MIT to POS_VEL takeover path")
                self._initial_reference(measured)
                self._begin_hold(measured, confirm_feedback=True)
                return measured - hold
            except BaseException as exc:
                # A failed switch can leave mixed drive modes. Never continue
                # streaming, re-enable or send a home trajectory into that state.
                if self._fault:
                    # The servo already owns the fault stop. Join its writer.
                    self.rebotarm.stop_control_loop()
                else:
                    self._stop_fault(exc)
                self._running = self._loop_started = False
                raise

    def _read_initial_pose(self, *, enabled):
        from .hardware_manager import PoseRejected

        q = self._arm_group.read_hold_positions(require_enabled=enabled)
        try:
            return self._takeover_measurement(q).copy()
        except RuntimeError as exc:
            raise PoseRejected(str(exc)) from exc

    def _reset_for_takeover(self, measured, target):
        # Always start at the post-enable reading, including after gravity mode.
        # Never use a clipped reference for the next packet either.
        super()._reset_for_takeover(measured, measured)
        self._hold_only = bool(np.any((measured < self._low) | (measured > self._high)))
        if self._hold_only:
            self.stream_error = "DM_HOLD_ONLY: 实测角度超出运动指令范围，仅保持原位"

    def _playback(self, dt):
        if not self._hold_only or self._takeover:
            return super()._playback(dt)
        # A folded stop can be within SDK feedback tolerance but outside the
        # command interval. Only repeat the exact latched sample. Do not widen
        # planner limits, track drifting feedback or accept a trajectory here.
        if not np.isfinite(dt) or not 0 < dt <= self._period + FEEDBACK_TIMEOUT_S:
            raise RuntimeError("Control cycle timeout")
        q, velocity = self._arm_group.read_motion_feedback(max_age=FEEDBACK_TIMEOUT_S)
        q, velocity = self._check_playback_feedback(q, velocity, dt)
        with self._changed:
            self._last_q = q
            if self._moving or self._stream.path is not None or self._ros_goal is not None:
                raise RuntimeError("Unexpected motion during measured hold")
        return q, velocity

    def require_motion(self):
        if self._hold_only:
            raise RuntimeError(self.stream_error)

    def _allowed(self, homing):
        return not self._hold_only and super()._allowed(homing)

    def _reset(self, q):
        super()._reset(q)
        self._confirm_hold = False
        self._hold_ticks = 0
        self._hold_only = False
        self.stream_error = None
        self._ros_goal = None
        self._ros_speed = self._limits[0].copy()

    def pause(self):
        """Release the servo for a mode switch. The next start remeasures all axes."""
        # Stop admitting SDK ticks before cancelling the writer. Otherwise
        # a packet in flight can be mistaken for a servo fault during handoff.
        with self._changed:
            draining = self._running
            if draining:
                self._draining = True
        if draining and not self._servo_free.wait(FEEDBACK_TIMEOUT_S):
            with self._changed:
                self._draining = False
            raise RuntimeError("Timed out waiting for the final POS_VEL write")
        self.rebotarm.stop_control_loop()
        if self.rebotarm.control_loop_active:
            raise RuntimeError("DM servo did not stop")
        with self._changed:
            self._running = self._loop_started = self._moving = False
            self._ros_goal = None
            self._changed.notify_all()

    def hold_measured(self):
        """Discard the pending path and any remaining slider travel."""
        with self._changed:
            if self._hold_only:
                return self._q_target.copy()
            self._ros_goal = None
            self.stream_error = None
            self._ros_speed = self._limits[0].copy()
            self._packet_speed = self._ros_speed
            self._moving = False
            self._goal_pose = self._home_tolerance = None
            hold = np.clip(self._last_q, self._low, self._high)
            self._stream = ReferenceStream(hold, self._period, self._limits)
            self._changed.notify_all()
            return hold.copy()

    def set_ros_target(self, positions, *, index=None, speed=None):
        with self._changed:
            self.require_motion()
            if not self._allowed(False):
                raise RuntimeError(self._fault or self.rebotarm.temperature_stop_reason
                                   or "DM position servo is not running")
            if self._moving or self._stream.path is not None:
                raise RuntimeError("SDK motion in progress")
            if index is None:
                goal = np.asarray(positions, dtype=float).copy()
                limits = self._limits[0].copy()
            else:
                if not np.isfinite(speed) or speed <= 0:
                    raise ValueError("invalid joint speed")
                goal = (self._ros_goal if self._ros_goal is not None else self._stream.ref.q).copy()
                goal[index] = positions
                limits = self._ros_speed.copy()
                limits[index] = min(speed, self._limits[0][index])
            if goal.shape != (self._n,) or not np.isfinite(goal).all():
                raise ValueError("expected six finite joint positions")
            # Encoders at the folded stops can be slightly outside command limits.
            self._ros_goal = np.clip(goal, self._low, self._high)
            self._ros_speed = limits

    def _advance_reference(self, dt, q, velocity):
        if self._ros_goal is None or self._stream.path is not None:
            self._ros_goal = None
            return super()._advance_reference(dt, q, velocity)

        previous = self._stream.ref.q
        step = self._ros_speed * min(dt, 1.2 * self._period)
        target = previous + np.clip(self._ros_goal - previous, -step, step)
        self._packet_speed = self._ros_speed
        if not np.array_equal(previous, target):
            pair = self._guard.step_contact(q, previous, target)
            if pair:
                # Stop advancing before contact, without disabling a healthy hold.
                self._ros_goal = None
                self.stream_error = f"DM_COLLISION: {pair[0]} / {pair[1]}"
            else:
                self.stream_error = None
                self._stream.ref = Reference.rest(target)
        return self._stream.ref
