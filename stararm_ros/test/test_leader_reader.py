import math
import os
import subprocess
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy

from stararm_driver import leader_reader


def test_read_only_feedback_and_incomplete_sample(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    uart = Mock()
    manager = Mock()
    manager.servos = {i: SimpleNamespace(angle_monitor=None) for i in range(7)}
    complete = True

    def monitor(ids, *, realtime):
        assert realtime
        assert all(manager.servos[i].angle_monitor is None for i in ids)
        for i in ids:
            if complete or i != 3:
                manager.servos[i].angle_monitor = i * 10.0
        return manager.servos

    manager.send_sync_servo_monitor.side_effect = monitor
    open_serial = Mock(return_value=uart)
    monkeypatch.setattr(leader_reader.serial, "Serial", open_serial)
    monkeypatch.setattr(leader_reader.fashionstar_uart_sdk, "UartServoManager",
                        Mock(return_value=manager))
    rclpy.init(args=["--ros-args", "-p", "port:=/fake-leader"])
    node = None
    try:
        node = leader_reader.LeaderReader()
        node.publisher = Mock()
        node.read_feedback()
        msg = node.publisher.publish.call_args.args[0]
        assert list(msg.name) == list(leader_reader.JOINTS)
        assert list(msg.position) == pytest.approx([math.radians(i * 10) for i in range(7)])
        complete = False
        node.read_feedback()
        assert node.publisher.publish.call_count == 1
        manager.stop_on_control_mode.assert_not_called()
        manager.reset_multi_turn_angle.assert_not_called()
        open_serial.assert_called_once_with(
            port="/fake-leader", baudrate=1000000, timeout=0, exclusive=True)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
    uart.close.assert_called_once()


def test_hardware_launches_fail_closed(tmp_path):
    config = tmp_path / "leader_follower.yaml"
    config.write_text(
        'leader:\n  ros__parameters:\n    enable_hardware: false\n    port: ""\n'
        'follower:\n  ros__parameters:\n    enable_hardware: false\n')
    for filename in ("leader.launch.py", "follower.launch.py"):
        command = ["ros2", "launch", "stararm_ros", filename, f"config:={config}"]
        disabled = subprocess.run(
            command, text=True, capture_output=True, timeout=15)
        assert disabled.returncode == 0
        assert "disabled" in disabled.stdout + disabled.stderr
        enabled = subprocess.run(
            command + ["enable_hardware:=true"], text=True, capture_output=True, timeout=15)
        assert enabled.returncode != 0
        expected = "port:=" if filename.startswith("leader") else "not implemented"
        assert expected in enabled.stdout + enabled.stderr
