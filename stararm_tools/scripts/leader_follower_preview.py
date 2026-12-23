#!/usr/bin/env python3
"""Publish a visual-only Star Arm FL follower joint-state preview."""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


JOINTS = tuple(f"joint{i}" for i in range(1, 7))
LIMITS = ((-2.27, 2.27), (0.0, 3.14), (-3.14, 0.0),
          (-1.57, 2.2), (-1.0471975511965976, 1.0471975511965976),
          (-3.14, 3.14))


class FollowerPreview(Node):
    def __init__(self):
        super().__init__("follower_preview")
        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.subscription = self.create_subscription(
            JointState, "leader_joint_states", self.on_joint_state, 10)
        self.get_logger().warn(
            "Simulation preview only: mapping is uncalibrated and does not check collisions; "
            "no hardware commands are sent")

    def on_joint_state(self, msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            self.get_logger().warn("Ignoring malformed leader joint state")
            return
        positions = dict(zip(msg.name, msg.position))
        if any(name not in positions or not math.isfinite(positions[name]) for name in JOINTS):
            self.get_logger().warn("Ignoring incomplete or non-finite leader joint state")
            return
        gripper = positions.get("joint7_left")
        if gripper is not None and not math.isfinite(gripper):
            self.get_logger().warn("Ignoring non-finite leader gripper position")
            return
        preview = JointState()
        preview.header.stamp = self.get_clock().now().to_msg()
        preview.name = list(JOINTS)
        preview.position = [
            min(upper, max(lower, positions[name]))
            for name, (lower, upper) in zip(JOINTS, LIMITS)
        ]
        if gripper is not None:
            preview.name.append("joint7_left")
            preview.position.append(min(1.57, max(0.0, gripper)))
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
