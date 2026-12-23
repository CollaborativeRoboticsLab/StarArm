import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


def stop_process(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait(timeout=5)


def test_simulation_preview(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()
    node = rclpy.create_node("simulation_preview_test")
    messages = []
    node.create_subscription(
        JointState, "/stararm_sim/follower/joint_states", messages.append, 10)
    leader = node.create_publisher(JointState, "/stararm_sim/leader/joint_states", 10)
    log_path = tmp_path / "follower.log"
    with log_path.open("w") as log:
        process = subprocess.Popen(
            ["ros2", "launch", "stararm_ros", "follower_sim.launch.py",
             "visualize:=false"], stdout=log, stderr=subprocess.STDOUT)
        try:
            def wait_for(predicate):
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    if predicate():
                        return
                    if process.poll() is not None:
                        break
                    rclpy.spin_once(node, timeout_sec=0.1)
                raise AssertionError("Preview did not respond:\n" + Path(log.name).read_text())

            wait_for(lambda: leader.get_subscription_count() > 0)
            msg = JointState()
            msg.name = [f"joint{i}" for i in range(1, 7)]
            msg.position = [0.2, -0.5, 0.6, -0.2, 0.3, 5.0]
            leader.publish(msg)
            wait_for(lambda: bool(messages))
            assert list(messages[-1].name) == msg.name
            assert list(messages[-1].position) == [0.2, 0.0, 0.6, -0.2, 0.3, 3.14]
            count = len(messages)
            msg.position[0] = float("nan")
            leader.publish(msg)
            end = time.monotonic() + 1
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            assert len(messages) == count
            assert node.count_publishers("/set_angle_topic") == 0
        finally:
            stop_process(process)
            node.destroy_node()
            rclpy.shutdown()


def test_simulation_launches_together(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()
    node = rclpy.create_node("simulation_launch_test")
    messages = []
    transforms = []
    node.create_subscription(
        JointState, "/stararm_sim/follower/joint_states", messages.append, 10)
    node.create_subscription(TFMessage, "/stararm_sim/follower/tf", transforms.append, 10)
    with (tmp_path / "launch.log").open("w") as log:
        leader = subprocess.Popen(
            ["ros2", "launch", "stararm_ros", "leader_sim.launch.py", "use_gui:=false"],
            stdout=log, stderr=subprocess.STDOUT)
        follower = subprocess.Popen(
            ["ros2", "launch", "stararm_ros", "follower_sim.launch.py"],
            stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 40
            while time.monotonic() < deadline:
                if messages and transforms:
                    break
                if leader.poll() is not None or follower.poll() is not None:
                    break
                rclpy.spin_once(node, timeout_sec=0.1)
            assert messages, Path(log.name).read_text()
            assert transforms, Path(log.name).read_text()
        finally:
            stop_process(follower)
            stop_process(leader)
            node.destroy_node()
            rclpy.shutdown()
