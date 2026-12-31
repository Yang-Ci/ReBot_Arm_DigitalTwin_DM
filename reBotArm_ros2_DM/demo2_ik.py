#!/usr/bin/env python3
"""B601-DM 逆运动学示例。启动仿真后调用 /rebotarm/move_to_pose_ik。"""
import rclpy
from rclpy.node import Node
from rebotarm_msgs.srv import MoveToPoseIK

NAMESPACE = "rebotarm"


class IKClient(Node):
    def __init__(self, namespace):
        super().__init__("ik_client")
        self.ns = namespace
        self.cli = self.create_client(MoveToPoseIK, f"/{namespace}/move_to_pose_ik")
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f"等待 /{namespace}/move_to_pose_ik 服务...")

    def solve(self, x, y, z):
        req = MoveToPoseIK.Request()
        req.target_pose.position.x = float(x)
        req.target_pose.position.y = float(y)
        req.target_pose.position.z = float(z)
        req.target_pose.orientation.w = 0.0

        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        resp = future.result()
        print(f"成功: {resp.success}")
        print(f"消息: {resp.message}")
        print(f"关节解: {list(resp.q_solution)}")
        return resp


def main():
    rclpy.init()
    print(f"命名空间 /{NAMESPACE}")
    node = IKClient(NAMESPACE)

    # 保留 DM 示例原有的目标位置。
    node.solve(0.34, -0.13, 0.20)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
