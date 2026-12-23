import json
import os
import signal
import subprocess
import time

import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
import yaml


@pytest.mark.parametrize("stop_due_to_gap", [False, True])
def test_live_recording(tmp_path, monkeypatch, stop_due_to_gap):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    root = tmp_path / "observations"
    config = tmp_path / "lerobot.yaml"
    config.write_text(yaml.safe_dump({"stararm_lerobot_recorder": {"ros__parameters": {
        "dataset_root": str(root), "fps": 5, "max_age_s": 2.0,
        "leader_topic": "/test/leader", "follower_topic": "/test/follower",
        "camera1_topic": "/test/top", "camera1_label": "topview",
        "camera2_topic": "/test/gripper", "camera2_label": "gripperview",
    }}}))
    rclpy.init()
    node = rclpy.create_node("observation_publisher")
    publishers = {
        "leader": node.create_publisher(JointState, "/test/leader", qos_profile_sensor_data),
        "follower": node.create_publisher(JointState, "/test/follower", qos_profile_sensor_data),
        "camera1": node.create_publisher(Image, "/test/top", qos_profile_sensor_data),
        "camera2": node.create_publisher(Image, "/test/gripper", qos_profile_sensor_data),
    }
    log_path = tmp_path / "recorder.log"
    with log_path.open("w") as log:
        process = subprocess.Popen(
            ["ros2", "launch", "stararm_lerobot", "record.launch.py", f"config:={config}"],
            stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 40
            while time.monotonic() < deadline and not all(
                    publisher.get_subscription_count() for publisher in publishers.values()):
                assert process.poll() is None, log_path.read_text()
                rclpy.spin_once(node, timeout_sec=0.1)
            assert all(publisher.get_subscription_count() for publisher in publishers.values())
            end = time.monotonic() + 3
            while time.monotonic() < end:
                assert process.poll() is None, log_path.read_text()
                stamp = node.get_clock().now().to_msg()
                for name in ("leader", "follower"):
                    msg = JointState()
                    msg.header.stamp = stamp
                    msg.name = [name]
                    msg.position = [0.25]
                    publishers[name].publish(msg)
                for name in ("camera1", "camera2"):
                    msg = Image()
                    msg.header.stamp = stamp
                    msg.width = msg.height = 16
                    msg.step = 48
                    msg.encoding = "rgb8"
                    msg.data = bytes([1, 2, 3]) * 256
                    publishers[name].publish(msg)
                rclpy.spin_once(node, timeout_sec=0.005)
                time.sleep(0.02)
            if not stop_due_to_gap:
                process.send_signal(signal.SIGINT)
            process.wait(timeout=30)
            if stop_due_to_gap:
                assert "Stopping recording: No new sample" in log_path.read_text()
            else:
                assert process.returncode == 0, log_path.read_text()
            info = json.loads((root / "meta" / "info.json").read_text())
            assert info["total_frames"] > 1
            assert "observation.images.gripperview" in info["features"]
            assert "action" not in info["features"]
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=30)
            node.destroy_node()
            rclpy.shutdown()
