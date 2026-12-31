"""Synchronize the DM MuJoCo viewer, image renderer and web wrist selector."""
from contextlib import nullcontext
from queue import Empty, SimpleQueue

import mujoco
from rcl_interfaces.msg import SetParametersResult
from rclpy.parameter import Parameter
from std_msgs.msg import String

from .wrist_cameras import WRIST_OPTIONS, WristCameraAssemblies


class WristControl:
    """Only the active simulation owns the model choice. Renderers follow it."""

    def __init__(self, node, *, follower=False):
        self.node = node
        selected = node.declare_parameter("wrist_camera_model", "none").value
        self.pending_keys = SimpleQueue()
        self.publisher = None
        self.rig = None
        # A custom scene may intentionally have no wrist-camera resources.
        if mujoco.mj_name2id(node.model, mujoco.mjtObj.mjOBJ_GEOM, "wrist_d405_camera_mount_link_0_0") < 0:
            return
        self.rig = WristCameraAssemblies(node.model, node.model_path)
        self.rig.select(selected)
        if not node.has_parameter("arm_namespace"):
            node.declare_parameter("arm_namespace", "rebotarm")
        ns = str(node.get_parameter("arm_namespace").value or "rebotarm").strip("/")
        topic = f"/{ns}/mujoco/wrist_camera_model"
        node.add_on_set_parameters_callback(self._on_parameter)
        if follower:
            node.create_subscription(String, topic, self._on_message, 1)
        else:
            self.publisher = node.create_publisher(String, topic, 1)
            node.create_subscription(String, topic + "/set", self._on_message, 1)
            # The passive viewer runs on another thread. Only the ROS executor
            # may mutate the model, under the same lock as the simulation.
            node.create_timer(0.04, self._drain_keys)
            # Newly connected rosbridge clients use volatile subscriptions.
            node.create_timer(1.0, self._publish)
            self._publish()
            node.get_logger().info(f"DM wrist: {self.rig.label}. Press C to cycle cameras.")

    def key_callback(self, keycode):
        if self.rig is not None and keycode in (ord("C"), ord("c")):
            self.pending_keys.put(True)

    def _drain_keys(self):
        count = 0
        try:
            while True:
                self.pending_keys.get_nowait()
                count += 1
        except Empty:
            pass
        if count:
            index = (WRIST_OPTIONS.index(self.rig.active) + count) % len(WRIST_OPTIONS)
            self._set(WRIST_OPTIONS[index])

    def _publish(self):
        if self.publisher is not None:
            self.publisher.publish(String(data=self.rig.active))

    def _set(self, name):
        if name in WRIST_OPTIONS and name != self.rig.active:
            self.node.set_parameters([Parameter("wrist_camera_model", value=name)])

    def _on_message(self, message):
        self._set(message.data)

    def _on_parameter(self, parameters):
        choices = [p.value for p in parameters if p.name == "wrist_camera_model"]
        if any(name not in WRIST_OPTIONS for name in choices):
            return SetParametersResult(successful=False, reason="Expected " + ", ".join(WRIST_OPTIONS))
        if choices and choices[-1] != self.rig.active:
            viewer = getattr(self.node, "_viewer", None)
            with viewer.lock() if viewer is not None else nullcontext():
                self.rig.select(choices[-1])
                mujoco.mj_camlight(self.node.model, self.node.data)
            self._publish()
            self.node.get_logger().info(f"DM wrist: {self.rig.label}")
        return SetParametersResult(successful=True)
