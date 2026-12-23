#!/usr/bin/env python3
"""Relay physical leader feedback to the simulation-only topic."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class LeaderRelay(Node):
    def __init__(self):
        super().__init__("leader_feedback_relay")
        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.subscription = self.create_subscription(
            JointState, "hardware_joint_states", self.publisher.publish, qos_profile_sensor_data)


def main():
    rclpy.init()
    node = LeaderRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
