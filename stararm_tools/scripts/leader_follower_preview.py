#!/usr/bin/env python3
"""Publish a visual-only, uncalibrated B601-RS joint-state preview."""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


JOINTS = tuple(f"joint{i}" for i in range(1, 7))
LIMITS = ((-2.8, 2.8), (0.0, 3.14), (0.0, 3.14),
          (-1.57, 1.57), (-1.57, 1.57), (-3.14, 3.14))


class FollowerPreview(Node):
    def __init__(self):
        super().__init__("follower_preview")
        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.subscription = self.create_subscription(
            JointState, "leader_joint_states", self.on_joint_state, 10)
        self.get_logger().warn(
            "Simulation preview only: identity mapping is uncalibrated; "
            "no hardware commands are sent and the gripper is not mapped")

    def on_joint_state(self, msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            self.get_logger().warn("Ignoring malformed leader joint state")
            return
        positions = dict(zip(msg.name, msg.position))
        if any(name not in positions or not math.isfinite(positions[name]) for name in JOINTS):
            self.get_logger().warn("Ignoring incomplete or non-finite leader joint state")
            return
        preview = JointState()
        preview.header.stamp = self.get_clock().now().to_msg()
        preview.name = list(JOINTS)
        preview.position = [
            min(upper, max(lower, positions[name]))
            for name, (lower, upper) in zip(JOINTS, LIMITS)
        ]
        self.publisher.publish(preview)


def main():
    rclpy.init()
    node = FollowerPreview()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
