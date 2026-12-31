from __future__ import annotations

from rclpy.qos import QoSProfile, ReliabilityPolicy
from rebotarm_msgs.msg import JointMotorCmd


class MotorPassthrough:
    def __init__(self, node, hardware, namespace: str, arbitration: str) -> None:
        self._node = node
        self._hardware = hardware
        self._arbitration = arbitration
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self._subscriptions = []
        for joint_name in hardware.joint_names:
            self._subscriptions.append(
                node.create_subscription(
                    JointMotorCmd,
                    f"/{namespace}/joints/{joint_name}/cmd",
                    self._make_joint_callback(joint_name),
                    qos,
                    callback_group=node.reentrant_group,
                )
            )
        if hardware.has_gripper:
            self._subscriptions.append(
                node.create_subscription(
                    JointMotorCmd,
                    f"/{namespace}/gripper/cmd",
                    self._gripper_callback,
                    qos,
                    callback_group=node.reentrant_group,
                )
            )

    def _make_joint_callback(self, joint_name: str):
        def _callback(msg: JointMotorCmd) -> None:
            # Never queue slider packets behind a blocking mode switch.
            if self._hardware.state_machine in ("SAFE_HOMING", "GRAVITY_COMP"):
                return
            with self._hardware.command_lock:
                if self._hardware.state_machine in ("SAFE_HOMING", "GRAVITY_COMP"):
                    return
                if self._hardware.state_machine == "TRAJ_RUNNING":
                    if self._arbitration == "reject":
                        self._node.get_logger().warn(
                            f"rejecting /joints/{joint_name}/cmd while trajectory is running"
                        )
                        return
                    self._node.get_logger().warn(
                        f"preempting trajectory for /joints/{joint_name}/cmd"
                    )
                    self._hardware.hold_current_position()

                try:
                    self._hardware.send_joint_motor_cmd(joint_name, msg)
                except Exception as exc:
                    self._node.get_logger().warn(f"joint cmd failed for {joint_name}: {exc}")
                finally:
                    self._node.publish_arm_status()

        return _callback

    def _gripper_callback(self, msg: JointMotorCmd) -> None:
        try:
            self._hardware.send_gripper_motor_cmd(msg)
        except Exception as exc:
            self._node.get_logger().warn(f"gripper cmd failed: {exc}")
        finally:
            self._node.publish_arm_status()
