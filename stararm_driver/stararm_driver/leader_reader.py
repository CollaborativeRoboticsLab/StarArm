"""Read Star Arm 102-LD joint feedback without commanding the servos."""

import math
import time

import fashionstar_uart_sdk
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial


JOINTS = tuple(f"joint{i}" for i in range(1, 7)) + ("joint7_left",)
SERVO_IDS = list(range(7))


class LeaderReader(Node):
    def __init__(self):
        super().__init__("stararm_leader_reader")
        self.declare_parameter("port", "")
        port = self.get_parameter("port").value
        if not isinstance(port, str) or not port.strip():
            raise ValueError("A leader serial port must be provided")
        self.uart = serial.Serial(port=port, baudrate=1000000, timeout=0, exclusive=True)
        try:
            self.manager = fashionstar_uart_sdk.UartServoManager(self.uart)
            self.publisher = self.create_publisher(JointState, "joint_states", 10)
            self.timer = self.create_timer(0.05, self.read_feedback)
        except Exception:
            self.uart.close()
            raise
        self.last_warning = 0.0
        self.get_logger().warn(
            "Read-only leader feedback is uncalibrated; no torque or reset command is sent")

    def read_feedback(self):
        for servo_id in SERVO_IDS:
            self.manager.servos[servo_id].angle_monitor = None
        samples = self.manager.send_sync_servo_monitor(SERVO_IDS, realtime=True)
        angles = [samples[servo_id].angle_monitor for servo_id in SERVO_IDS]
        if any(value is None or not math.isfinite(value) for value in angles):
            now = time.monotonic()
            if now - self.last_warning >= 5.0:
                self.get_logger().warn("Incomplete leader feedback; not publishing a joint state")
                self.last_warning = now
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINTS)
        msg.position = [math.radians(angle) for angle in angles]
        self.publisher.publish(msg)

    def destroy_node(self):
        self.uart.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LeaderReader()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
