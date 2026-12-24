import os
from pathlib import Path
import signal
import subprocess
import time

import pytest
import rclpy
from rclpy.parameter import parameter_dict_from_yaml_file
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


def test_hardware_launch_yaml_and_override(tmp_path):
    config = tmp_path / "leader_follower.yaml"
    config.write_text(
        'leader:\n  ros__parameters:\n    enable_hardware: true\n    port: ""\n'
        'follower:\n  ros__parameters:\n    enable_hardware: true\n')
    for launch_file, error in (
            ("leader.launch.py", "Set port"),
            ("follower.launch.py", "not implemented")):
        command = ["ros2", "launch", "stararm_ros", launch_file, f"config:={config}"]
        blocked = subprocess.run(command, text=True, capture_output=True, timeout=15)
        assert blocked.returncode != 0
        assert error in blocked.stdout + blocked.stderr
        overridden = subprocess.run(
            command + ["enable_hardware:=false"], text=True, capture_output=True, timeout=15)
        assert overridden.returncode == 0
    config.write_text('follower:\n  enable_hardware: false\n')
    invalid = subprocess.run(
        ["ros2", "launch", "stararm_ros", "follower.launch.py", f"config:={config}"],
        text=True, capture_output=True, timeout=15)
    assert invalid.returncode != 0
    assert "valid ROS parameter file" in invalid.stdout + invalid.stderr


def test_leader_uses_yaml_port_and_cli_override(tmp_path):
    config = tmp_path / "leader_follower.yaml"
    config.write_text(
        'leader:\n  ros__parameters:\n'
        '    enable_hardware: true\n    port: "/nonexistent-yaml-leader"\n')
    command = ["ros2", "launch", "stararm_ros", "leader.launch.py", f"config:={config}"]
    from_yaml = subprocess.run(command, text=True, capture_output=True, timeout=20)
    assert "/nonexistent-yaml-leader" in from_yaml.stdout + from_yaml.stderr
    overridden = subprocess.run(
        command + ["port:=/nonexistent-cli-leader"], text=True, capture_output=True, timeout=20)
    assert "/nonexistent-cli-leader" in overridden.stdout + overridden.stderr
    assert "/nonexistent-yaml-leader" not in overridden.stdout + overridden.stderr


def test_default_config_is_ros_parameter_yaml():
    path = Path(__file__).parents[1] / "config" / "leader_follower.yaml"
    context = rclpy.context.Context()
    rclpy.init(args=["--ros-args", "--params-file", str(path)], context=context)
    try:
        for section in ("leader", "leader_sim", "follower", "follower_sim", "tools"):
            assert parameter_dict_from_yaml_file(str(path), target_nodes=[section])
    finally:
        rclpy.shutdown(context=context)


def test_fl_follower_preview(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()
    node = rclpy.create_node("fl_preview_test")
    messages = []
    transforms = []
    node.create_subscription(
        JointState, "/stararm_sim/follower/joint_states", messages.append, 10)
    node.create_subscription(TFMessage, "/stararm_sim/follower/tf", transforms.append, 10)
    leader = node.create_publisher(JointState, "/stararm_sim/leader/joint_states", 10)
    with (tmp_path / "follower.log").open("w") as log:
        process = subprocess.Popen(
            ["ros2", "launch", "stararm_ros", "follower_sim.launch.py", "use_rviz:=false"],
            stdout=log, stderr=subprocess.STDOUT)
        try:
            def wait_for(predicate):
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    if predicate():
                        return
                    if process.poll() is not None:
                        break
                    rclpy.spin_once(node, timeout_sec=0.1)
                raise AssertionError(Path(log.name).read_text())

            wait_for(lambda: leader.get_subscription_count() > 0)
            msg = JointState()
            msg.name = [f"joint{i}" for i in range(1, 7)] + ["joint7_left"]
            msg.position = [0.2, 0.5, -0.6, -0.2, 0.3, 5.0, 0.785]
            leader.publish(msg)
            wait_for(lambda: bool(messages) and bool(transforms))
            assert list(messages[-1].name) == msg.name
            assert list(messages[-1].position) == pytest.approx(
                [0.2, 0.5, -0.6, -0.2, 0.3, 3.14, 0.785])
            count = len(messages)
            msg.position[-1] = float("nan")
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


def test_fl_leader_and_follower_launches(tmp_path, monkeypatch):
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
            ["ros2", "launch", "stararm_ros", "leader_sim.launch.py",
             "use_gui:=false", "use_rviz:=false"],
            stdout=log, stderr=subprocess.STDOUT)
        follower = subprocess.Popen(
            ["ros2", "launch", "stararm_ros", "follower_sim.launch.py", "use_rviz:=false"],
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


def test_hardware_feedback_drives_simulated_twin_and_follower(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()
    node = rclpy.create_node("physical_feedback_test")
    twin_states, follower_states = [], []
    node.create_subscription(
        JointState, "/stararm_sim/leader/joint_states", twin_states.append, 10)
    node.create_subscription(
        JointState, "/stararm_sim/follower/joint_states", follower_states.append, 10)
    physical = node.create_publisher(JointState, "/stararm/leader/joint_states", 10)
    with (tmp_path / "hardware_feedback.log").open("w") as log:
        twin = subprocess.Popen(
            ["ros2", "launch", "stararm_ros", "leader_sim.launch.py",
             "use_hardware_teleop:=true", "use_rviz:=false"],
            stdout=log, stderr=subprocess.STDOUT)
        follower = subprocess.Popen(
            ["ros2", "launch", "stararm_ros", "follower_sim.launch.py", "use_rviz:=false"],
            stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 40
            while time.monotonic() < deadline and physical.get_subscription_count() == 0:
                rclpy.spin_once(node, timeout_sec=0.1)
            assert physical.get_subscription_count() > 0, Path(log.name).read_text()
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.1)
            assert not twin_states and not follower_states
            msg = JointState()
            msg.name = [f"joint{i}" for i in range(1, 7)] + ["joint7_left"]
            msg.position = [0.2, 0.5, -0.6, -0.2, 0.3, 0.1, 0.785]
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline and not (twin_states and follower_states):
                physical.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.1)
            assert twin_states and follower_states, Path(log.name).read_text()
            assert list(twin_states[-1].position) == pytest.approx(msg.position)
            assert list(follower_states[-1].position) == pytest.approx(msg.position)
        finally:
            stop_process(follower)
            stop_process(twin)
            node.destroy_node()
            rclpy.shutdown()
