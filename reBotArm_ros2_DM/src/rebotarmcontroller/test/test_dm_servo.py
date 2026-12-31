"""Run the actual DM SDK servo and gravity loop without access to a motor bus."""

from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebotarmcontroller.hardware_manager import HardwareManager  # noqa: E402


class Motor:
    def __init__(self, motor_id, feedback_id):
        self.state = SimpleNamespace(
            pos=0., vel=0., torq=0., can_id=motor_id, arbitration_id=feedback_id,
            t_mos=25., t_rotor=25., status_code=0, fault_code=0,
        )
        self.seq = 0
        self.vel_limit = None
        self.mit_packets = 0
        self.positions = []

    def get_state_snapshot(self):
        self.seq += 1
        return SimpleNamespace(state=self.state, feedback_sequence=self.seq, feedback_age_s=0.)

    def get_state(self):
        return self.state

    def enable(self):
        self.state.status_code = 1

    def disable(self):
        self.state.status_code = 0

    def ensure_mode(self, mode, timeout):
        self.mode = mode

    def send_pos_vel(self, position, speed):
        self.state.pos = position
        self.vel_limit = speed
        self.positions.append(position)

    def send_mit(self, position, velocity, kp, kd, torque):
        assert np.isfinite([position, velocity, kp, kd, torque]).all()
        self.mit_packets += 1

    def request_feedback(self):
        pass

    def write_register_f32(self, *args):
        pass


class Bus:
    def __init__(self):
        self.motors = {}

    def add_damiao_motor(self, motor_id, feedback_id, model):
        self.motors[motor_id] = Motor(motor_id, feedback_id)
        # Start unfolded. At zero, positive J4 would contact link2.
        if motor_id == 3:
            self.motors[motor_id].state.pos = -.5
        return self.motors[motor_id]

    def disable_all(self):
        for motor in self.motors.values():
            motor.disable()

    def poll_feedback_once(self):
        pass

    def shutdown(self):
        pass

    def close(self):
        pass


def wait_for(predicate):
    deadline = time.monotonic() + 2.
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(.005)


def slider(position):
    return SimpleNamespace(
        mode=1, use_pos=True, pos=position, use_vel=False, use_kp=False, use_kd=False,
        use_tau=False, use_vlim=True, vlim=.4,
    )


@pytest.fixture
def dm():
    if not any((p / "reBotArm_control_py").is_dir() for p in HardwareManager._sdk_candidates()):
        pytest.skip("requires the DM SDK")
    pytest.importorskip("motorbridge")
    pytest.importorskip("pinocchio")
    manager = HardwareManager(channel="offline_test_bus")
    bus = Bus()
    with patch.object(manager.arm, "_make_controller", return_value=bus):
        manager.connect()
        try:
            yield manager, bus.motors
        finally:
            manager.disable()
            manager.shutdown()


def test_slider_gravity_and_pos_vel_takeover(dm):
    hw, motors = dm
    hw.send_joint_motor_cmd("joint4", slider(.04))
    hw.send_joint_motor_cmd("joint2", slider(-.03))
    wait_for(lambda: motors[4].state.pos == .04 and motors[2].state.pos == -.03)
    assert motors[4].vel_limit == .4
    time.sleep(.05)
    assert motors[4].state.pos == .04
    hw.start_gravity_compensation()
    wait_for(lambda: motors[4].mit_packets > 5)
    assert hw.gravity_compensation_active() and hw.gripper_assist_active()
    assert hw.mode == "mit" and hw.state_machine == "GRAVITY_COMP"
    motors[4].state.pos = .09
    wait_for(lambda: np.isclose(hw.gravity_compensation_target()[3], .09))
    hw.stop_gravity_compensation()
    assert hw.control_loop_active and hw.mode == "mit"
    assert not hw.gravity_compensation_active()
    assert not hw.gripper_assist_active()
    assert motors[4].state.pos == .09
    hw.send_joint_motor_cmd("joint4", slider(-.02))
    assert hw.mode == "pos_vel" and hw.control_loop_active
    wait_for(lambda: motors[4].state.pos == -.02)


def test_gravity_failure_preserves_servo_and_reports_fault(dm):
    hw, motors = dm
    with patch.object(hw, "_gravity_torque", side_effect=ValueError("bad model")):
        with pytest.raises(RuntimeError, match="bad model"):
            hw.start_gravity_compensation()
    assert hw.control_loop_active and hw.mode == "pos_vel"
    assert "bad model" in hw.gravity_compensation_fault()
    with patch.object(hw, "start_gripper_assist", side_effect=RuntimeError("no gripper")):
        with pytest.raises(RuntimeError, match="restored POS_VEL"):
            hw.start_gravity_compensation()
    assert hw.control_loop_active and not hw.gravity_compensation_active()
    assert hw.mode == "pos_vel"
    hw.send_joint_motor_cmd("joint4", slider(-.03))
    wait_for(lambda: motors[4].state.pos == -.03)


def test_collision_stops_stream_without_disabling_feedback(dm):
    hw, motors = dm
    hw.send_joint_motor_cmd("joint3", slider(0.))
    wait_for(lambda: motors[3].state.pos == 0.)
    hw.send_joint_motor_cmd("joint4", slider(.04))
    wait_for(lambda: any("DM_COLLISION" in code for code in hw.error_codes))
    assert hw.control_loop_active and hw.enabled
    assert 0 <= motors[4].state.pos < .04
    hw.send_joint_motor_cmd("joint4", slider(-.02))
    wait_for(lambda: motors[4].state.pos == -.02)
    assert not hw.error_codes


FOLDED = np.array([-.0188828, -.0078201, .0062943, .0478754, -.0074387, -.0009537])
NEAR_ZERO = np.full(6, np.deg2rad(-.011))


class PoseBus(Bus):
    def __init__(self, pose, enabled_pose=None):
        super().__init__()
        self.pose = pose
        self.enabled_pose = enabled_pose

    def add_damiao_motor(self, motor_id, feedback_id, model):
        motor = super().add_damiao_motor(motor_id, feedback_id, model)
        if motor_id <= 6:
            motor.state.pos = self.pose[motor_id - 1]
            if self.enabled_pose is not None:
                def enable():
                    motor.state.pos = self.enabled_pose[motor_id - 1]
                    motor.state.status_code = 1

                motor.enable = enable
        return motor


@pytest.fixture
def unconnected_dm():
    if not any((p / "reBotArm_control_py").is_dir() for p in HardwareManager._sdk_candidates()):
        pytest.skip("requires the DM SDK")
    pytest.importorskip("motorbridge")
    pytest.importorskip("pinocchio")
    return HardwareManager(channel="offline_test")


@pytest.mark.parametrize("pose", [FOLDED, NEAR_ZERO])
def test_cold_start_holds_post_enable_sample_without_projection(unconnected_dm, pose):
    hw = unconnected_dm
    bus = PoseBus(pose - 0.0001, enabled_pose=pose)
    with patch.object(hw.arm, "_make_controller", return_value=bus):
        hw.connect()
        try:
            wait_for(lambda: len(bus.motors[6].positions) >= 20)
            assert hw.enabled and hw.control_loop_active
            for i, expected in enumerate(pose, 1):
                assert set(bus.motors[i].positions) == {expected}
            np.testing.assert_array_equal(hw.hold_current_position(), pose)
            if pose is FOLDED:
                with pytest.raises(RuntimeError, match="DM_HOLD_ONLY"):
                    hw.send_joint_motor_cmd("joint4", slider(-.03))
                for command in (hw.safe_home, hw.start_gravity_compensation, lambda: hw.set_mode("mit")):
                    with pytest.raises(RuntimeError, match="DM_HOLD_ONLY"):
                        command()
                assert hw.enabled and hw.control_loop_active
                assert hw.endpos_ctrl._high[2] == 0.
                assert set(bus.motors[3].positions) == {pose[2]}
                # SDK motion feedback guard is still active on the hold path.
                bus.motors[1].state.pos += .001
                wait_for(lambda: not hw.control_loop_active)
                assert "Measured arm in collision" in hw.endpos_ctrl._fault
                wait_for(lambda: bus.motors[3].state.status_code == 0)
            else:
                hw.send_joint_motor_cmd("joint4", slider(-.03))
                wait_for(lambda: bus.motors[4].state.pos == -.03)
        finally:
            hw.disable()
            hw.shutdown()


def test_runtime_check_blocks_first_move_from_in_range_contact(unconnected_dm):
    hw = unconnected_dm
    pose = FOLDED.copy()
    pose[2] = 0.
    bus = PoseBus(pose)
    with patch.object(hw.arm, "_make_controller", return_value=bus):
        hw.connect()
        try:
            wait_for(lambda: len(bus.motors[6].positions) >= 5)
            hw.send_joint_motor_cmd("joint4", slider(-.03))
            wait_for(lambda: any("DM_COLLISION" in e for e in hw.error_codes))
            assert set(bus.motors[4].positions) == {pose[3]}
            assert hw.enabled
        finally:
            hw.disable()
            hw.shutdown()


def test_invalid_feedback_prevents_enable_and_can_retry(unconnected_dm):
    from rebotarmcontroller.hardware_manager import PoseRejected

    hw = unconnected_dm
    invalid = FOLDED.copy()
    invalid[2] = .3
    with patch.object(hw.arm, "_make_controller", return_value=PoseBus(invalid)), patch.object(
            Motor, "enable", side_effect=AssertionError("unexpected enable")):
        with pytest.raises(PoseRejected, match="outside feedback limits"):
            hw.connect()
        assert not hw.enabled and not hw.control_loop_active

    bus = PoseBus(NEAR_ZERO)
    with patch.object(hw.arm, "_make_controller", return_value=bus):
        hw.connect()
        try:
            assert hw.enabled and hw.control_loop_active
            assert bus.motors[4].send_pos_vel._rebotarm_locked
        finally:
            hw.disable()
            hw.shutdown()


def test_bad_post_enable_feedback_stops_without_a_position_packet(unconnected_dm):
    hw = unconnected_dm
    bus = PoseBus(NEAR_ZERO, enabled_pose=np.full(6, np.nan))
    with patch.object(hw.arm, "_make_controller", return_value=bus):
        with pytest.raises(RuntimeError, match="non-finite feedback"):
            hw.connect()
    assert not hw.enabled and not hw.control_loop_active
    assert all(not m.positions and m.state.status_code == 0 for m in bus.motors.values())


def test_repeated_gravity_switches_hold_each_joint_before_switching_next(dm):
    from motorbridge import Mode

    hw, motors = dm
    events = []
    for i in range(1, 7):
        motor = motors[i]

        def record(method, name, axis):
            def call(*args, **kwargs):
                events.append((axis, name, args))
                return method(*args, **kwargs)
            return call

        for name in ("enable", "ensure_mode", "send_pos_vel", "send_mit", "write_register_f32"):
            setattr(motor, name, record(getattr(motor, name), name, i))

    with patch.object(hw.arm.arm, "mode_pos_vel", side_effect=AssertionError("cold initialization")):
        for n, angle in enumerate((-.54, -.58, -.62)):
            hw.start_gravity_compensation()
            if n == 0:
                writer = hw.arm._ctrl_thread
            assert hw.arm._ctrl_thread is writer
            motors[3].state.pos = angle
            wait_for(lambda: np.isclose(hw._gravity_comp_q_last[2], angle))
            assert hw.start_gravity_compensation() is None
            hw.stop_gravity_compensation()
            assert hw.stop_gravity_compensation() is None
            assert hw.enabled and hw.control_loop_active and hw.mode == "mit"
            assert not hw.gravity_compensation_active() and hw.arm._ctrl_thread is writer
            count = len(events)
            wait_for(lambda: len(events) > count + 18)
            hold = [e[2] for e in events[count:] if e[:2] == (3, "send_mit")]
            assert hold and all(p[0] == angle and p[2] == hw.arm.arm._mit_kp[2] for p in hold)
            assert all(abs(p[4]) > .01 for p in hold)
            assert sum(e[1] == "ensure_mode" for e in events) == 6
            assert not any(e[1] in ("enable", "write_register_f32") for e in events)
        hw.ensure_pos_vel_control()
        switches = [k for k, e in enumerate(events) if e[1] == "ensure_mode"]
        assert len(switches) == 12
        for k in switches:
            axis, _, (mode, _) = events[k]
            packet = "send_mit" if mode == Mode.MIT else "send_pos_vel"
            assert events[k + 1][:2] == (axis, packet)
        assert events[switches[8] + 1][2][0] == angle
        assert hw.mode == "pos_vel"


def test_gripper_setup_does_not_delay_arm_writer_or_use_up_fade(dm):
    hw, motors = dm
    start_assist = hw.start_gripper_assist

    def delayed_assist():
        packets = motors[3].mit_packets
        wait_for(lambda: motors[3].mit_packets > packets + 3)
        assert hw._gravity_comp_transition_started_at is None
        assert hw._gravity_transition_blend() == 0.
        start_assist()

    with patch.object(hw, "start_gripper_assist", delayed_assist):
        hw.start_gravity_compensation()
    assert hw._gravity_comp_transition_started_at is not None
    hw.stop_gravity_compensation()


def test_failed_gravity_exit_does_not_reenable_mixed_modes(dm):
    hw, motors = dm
    hw.start_gravity_compensation()
    hw.stop_gravity_compensation()
    with patch.object(motors[3], "ensure_mode", side_effect=RuntimeError("switch failed")):
        with pytest.raises(RuntimeError, match="switch failed"):
            hw.ensure_pos_vel_control()
    assert not hw.control_loop_active and not hw.enabled
    assert not hw.gravity_compensation_active()
    assert not hw.gripper_assist_active()
    assert "switch failed" in hw.gravity_compensation_fault()
    hw.stop_gravity_compensation()
    assert all(m.state.status_code == 0 for m in motors.values())


def test_mit_hold_keeps_collision_guard_and_does_not_follow_drift(dm):
    hw, motors = dm
    hw.start_gravity_compensation()
    hw.stop_gravity_compensation()
    target = hw._gravity_comp_q_target.copy()
    motors[3].state.pos += .002
    wait_for(lambda: hw._gravity_comp_q_last[2] == motors[3].state.pos)
    np.testing.assert_array_equal(hw._gravity_comp_q_target, target)
    wait_for(lambda: bool(hw._gravity_reports))
    phase, elapsed, peak, delta = hw.next_gravity_report()
    assert phase == "hold" and elapsed >= .25
    assert peak[2] == pytest.approx(.002) and delta[2] == pytest.approx(.002)
    with patch.object(hw.endpos_ctrl._guard, "contact", return_value=("link4", "link2")):
        motors[3].state.pos += .001
        wait_for(lambda: not hw.control_loop_active)
    assert not hw.enabled and "collision" in hw.gravity_compensation_fault()


def test_restart_with_gripper_failure_keeps_six_axis_hold(dm):
    hw, motors = dm
    hw.start_gravity_compensation()
    hw.stop_gravity_compensation()
    before = motors[3].mit_packets
    with patch.object(hw, "start_gripper_assist", side_effect=RuntimeError("J7 error")):
        with pytest.raises(RuntimeError, match="J7 error"):
            hw.start_gravity_compensation()
    wait_for(lambda: motors[3].mit_packets > before + 4)
    assert hw._mit_hold and not hw.gravity_compensation_active()
    hw.start_gravity_compensation()
    assert hw.gravity_compensation_active()
    hw.disable()
    assert not hw.control_loop_active and not hw.enabled
    hw.enable()
    assert hw.mode == "pos_vel" and hw.control_loop_active and hw.enabled


def test_immediate_home_waits_for_new_feedback_on_slowest_axis(dm):
    hw, motors = dm
    hw.start_gravity_compensation()
    hw.stop_gravity_compensation()
    hw.set_state_machine("SAFE_HOMING")
    ctrl = hw.endpos_ctrl
    snapshot = motors[6].get_state_snapshot
    repeated = []

    def slow_last_axis():
        if ctrl._confirm_hold and len(repeated) < 5:
            if not repeated:
                repeated.append(snapshot())
            else:
                repeated.append(repeated[0])
            return repeated[0]
        return snapshot()

    with patch.object(motors[6], "get_state_snapshot", slow_last_axis):
        hw.ensure_pos_vel_control()
    assert len(repeated) == 5 and motors[6].seq > repeated[0].feedback_sequence
    assert hw.state_machine == "SAFE_HOMING" and hw.mode == "pos_vel"
    assert set(motors[3].positions) == {-.5}
    hw.safe_home(max_vel=.8)
    hw.verify_home()
    assert hw.enabled and hw.control_loop_active


def test_fault_after_first_pos_vel_hold_aborts_before_trajectory(dm):
    hw, motors = dm
    hw.start_gravity_compensation()
    hw.stop_gravity_compensation()
    hw.begin_trajectory()
    send = motors[1].send_pos_vel

    def lose_enable(*args):
        send(*args)
        if hw.endpos_ctrl._confirm_hold:
            motors[1].state.status_code = 0

    with patch.object(motors[1], "send_pos_vel", lose_enable):
        with pytest.raises(RuntimeError, match="joint1: drive fault.*status=0"):
            hw.ensure_pos_vel_control()
    assert not hw.enabled and not hw.control_loop_active
    assert set(motors[3].positions) == {-.5}
    with patch.object(Motor, "enable", side_effect=AssertionError("unexpected re-enable")):
        with pytest.raises(RuntimeError, match="joint1: drive fault"):
            hw.ensure_pos_vel_control()


def test_slow_pos_vel_switch_refreshes_both_modes(dm):
    hw, motors = dm
    hw.start_gravity_compensation()
    hw.stop_gravity_compensation()
    hw.begin_trajectory()
    original = motors[3].ensure_mode
    counts = []

    def slow_ack(*args):
        counts.append((len(motors[1].positions), motors[6].mit_packets))
        time.sleep(2 * hw.endpos_ctrl._period)
        original(*args)

    with patch.object(motors[3], "ensure_mode", slow_ack):
        hw.ensure_pos_vel_control()
    assert len(motors[1].positions) > counts[0][0] + 1
    assert motors[6].mit_packets > counts[0][1]
    assert hw.state_machine == "TRAJ_RUNNING"
    hw.endpos_ctrl.set_ros_target(np.array([0., 0., -.48, 0., 0., 0.]))
    wait_for(lambda: motors[3].state.pos == -.48)


def test_failed_gripper_hold_blocks_trajectory_until_stop_confirmed(dm):
    hw, _ = dm
    hw.start_gravity_compensation()
    with patch.object(hw, 'hold_gripper_current', side_effect=RuntimeError("J7 busy")):
        with pytest.raises(RuntimeError, match="J7 busy"):
            hw.stop_gravity_compensation()
        with pytest.raises(RuntimeError, match="GRAVITY_COMP"):
            hw.begin_trajectory()
    assert hw.enabled and hw._mit_hold and hw.control_loop_active
    hw.stop_gravity_compensation()
    assert hw.state_machine == "IDLE" and not hw.gripper_assist_active()
    hw.begin_trajectory()
    hw.ensure_pos_vel_control()
    assert hw.state_machine == "TRAJ_RUNNING" and hw.mode == "pos_vel"


@pytest.mark.parametrize("state,write_fault", [
    ("SAFE_HOMING", False), ("TRAJ_RUNNING", False), ("SAFE_HOMING", True),
])
def test_takeover_during_final_mit_write(dm, state, write_fault):
    """Force a switch between the MIT feedback check and SDK command lock."""
    hw, motors = dm
    hw.start_gravity_compensation()
    hw.stop_gravity_compensation()
    hw.set_state_machine(state)
    writer = hw.arm._ctrl_thread
    send = hw.arm.arm.send_mit
    takeover = hw._return_to_position_control
    in_flight = threading.Event()
    switching = threading.Event()
    completed = threading.Event()

    def delayed_send(*args, **kwargs):
        if threading.current_thread() is writer and not in_flight.is_set():
            in_flight.set()
            assert switching.wait(1.)
            # Model bus contention while a home/trajectory request is entering.
            time.sleep(.012)
            if write_fault:
                raise RuntimeError("MIT write failed")
            send(*args, **kwargs)
            completed.set()
        else:
            send(*args, **kwargs)

    def takeover_during_write():
        switching.set()
        takeover()

    with (
        patch.object(hw.arm.arm, "send_mit", delayed_send),
        patch.object(hw, "_return_to_position_control", takeover_during_write),
        patch.object(hw.arm, "disable_all", wraps=hw.arm.disable_all) as disable,
    ):
        assert in_flight.wait(1.)
        if write_fault:
            with pytest.raises(RuntimeError, match="MIT write failed"):
                hw.ensure_pos_vel_control()
            disable.assert_called_once()
            assert not hw.enabled and not hw.control_loop_active
            assert hw.mode == "mit"
            return
        hw.ensure_pos_vel_control()
        assert completed.is_set() and not writer.is_alive()
        disable.assert_not_called()
    assert hw.enabled and hw.control_loop_active and hw.mode == "pos_vel"
    assert hw.state_machine == state and hw.endpos_ctrl._fault is None
    assert set(motors[3].positions) == {-.5}
    if state == "SAFE_HOMING":
        hw.safe_home(max_vel=.8)
        hw.verify_home()
    else:
        hw.endpos_ctrl.set_ros_target(np.array([0., 0., -.48, 0., 0., 0.]))
        wait_for(lambda: motors[3].state.pos == -.48)
