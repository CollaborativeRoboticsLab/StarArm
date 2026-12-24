import os
from pathlib import Path
import signal
import subprocess
import time

import pytest
import rclpy
from rclpy.parameter import parameter_dict_from_yaml_file
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import yaml
from ament_index_python.packages import get_package_prefix


@pytest.mark.parametrize(("follower_type", "confirmation"), [
    ("rebotarm", "SAVE"), ("stararm", "SAVE"), ("stararm", "cancel"),
])
def test_interactive_capture_from_ros_feedback(tmp_path, monkeypatch, follower_type, confirmation):
    if follower_type == "rebotarm":
        JointMotorState = pytest.importorskip("rebotarm_msgs.msg").JointMotorState

    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    output = tmp_path / "mapping.yaml"
    config = tmp_path / "capture.yaml"
    gripper_joint = "gripper" if follower_type == "rebotarm" else "joint7_left"
    config.write_text(yaml.safe_dump({"stararm_calibration_capture": {"ros__parameters": {
        "leader": {"id": "test_leader", "joint_states_topic": "/test/leader",
                   "arm_joints": ["joint1"], "gripper_joint": "joint7_left"},
        "follower": {"id": "test_follower", "type": follower_type,
                     "joint_states_topic": "/test/follower", "gripper_topic": "/test/gripper",
                     "arm_joints": ["joint1"], "gripper_joint": gripper_joint},
        "output_file": str(output), "max_stamp_skew_s": 0.5,
    }}}))
    rclpy.init()
    node = rclpy.create_node("calibration_test_publisher")
    leader_pub = node.create_publisher(JointState, "/test/leader", qos_profile_sensor_data)
    follower_pub = node.create_publisher(JointState, "/test/follower", qos_profile_sensor_data)
    gripper_pub = None
    if follower_type == "rebotarm":
        gripper_pub = node.create_publisher(JointMotorState, "/test/gripper", qos_profile_sensor_data)
    log_path = tmp_path / "capture.log"
    with log_path.open("w") as log:
        process = subprocess.Popen(
            ["ros2", "run", "stararm_calibration", "capture",
             "--ros-args", "--params-file", str(config)],
            stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, text=True)
        try:
            def wait_for(predicate, publish=None):
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    if predicate():
                        return
                    assert process.poll() is None, log_path.read_text()
                    if publish is not None:
                        publish()
                    rclpy.spin_once(node, timeout_sec=0.02)
                    time.sleep(0.01)
                raise AssertionError(log_path.read_text())

            wait_for(lambda: leader_pub.get_subscription_count() > 0
                     and follower_pub.get_subscription_count() > 0
                     and (gripper_pub is None or gripper_pub.get_subscription_count() > 0))

            def publish(leader_value, follower_value, gripper_value):
                stamp = node.get_clock().now().to_msg()
                leader = JointState()
                leader.header.stamp = stamp
                leader.name = ["joint1", "joint7_left"]
                leader.position = [leader_value, leader_value]
                follower = JointState()
                follower.header.stamp = stamp
                follower.name = ["joint1"]
                follower.position = [follower_value]
                if gripper_pub is None:
                    follower.name.append(gripper_joint)
                    follower.position.append(gripper_value)
                leader_pub.publish(leader)
                follower_pub.publish(follower)
                if gripper_pub is not None:
                    gripper = JointMotorState()
                    gripper.header.stamp = stamp
                    gripper.joint_name = gripper_joint
                    gripper.position = gripper_value
                    gripper_pub.publish(gripper)

            samples = [
                ("A", "joint1", "joint1", 1.0, 4.0, 0.0),
                ("B", "joint1", "joint1", 2.0, 2.0, 0.0),
                ("A", "joint7_left", gripper_joint, 0.2, 0.0, 0.0),
                ("B", "joint7_left", gripper_joint, 0.8, 0.0, 5.0),
            ]
            for label, leader_name, follower_name, leader, follower, gripper in samples:
                wait_for(lambda: f"Press Enter to capture {label} for {leader_name} -> "
                         f"{follower_name}." in log_path.read_text())
                process.stdin.write("\n")
                process.stdin.flush()
                wait_for(lambda: f"Captured {label} for {leader_name}." in log_path.read_text(),
                         lambda: publish(leader, follower, gripper))
            wait_for(lambda: "Type SAVE to write this mapping" in log_path.read_text())
            process.stdin.write(f"{confirmation}\n")
            process.stdin.flush()
            process.wait(timeout=15)
            assert process.returncode == 0, log_path.read_text()
            if confirmation != "SAVE":
                assert not output.exists()
                assert "Capture cancelled" in log_path.read_text()
                return
            values = yaml.safe_load(output.read_text())["stararm_calibration_mapping"]["ros__parameters"]
            assert values["leader_id"] == "test_leader"
            assert values["follower_id"] == "test_follower"
            assert values["leader_topic"] == "/test/leader"
            assert values["follower_topic"] == "/test/follower"
            assert values["leader_joints"] == ["joint1", "joint7_left"]
            assert values["follower_joints"] == ["joint1", gripper_joint]
            assert values["scales"] == pytest.approx([-2.0, 5.0 / 0.6])
            assert values["offsets"] == pytest.approx([6.0, -5.0 / 3.0])
            assert values["follower_sources"][-1] == (
                "gripper_motor_state" if follower_type == "rebotarm" else "joint_state")
            assert values["follower_units"][-1] == (
                "native_motor_position" if follower_type == "rebotarm" else "radians")
            assert values["hardware_validated"] is False
            assert node.count_publishers("/set_angle_topic") == 0
            assert parameter_dict_from_yaml_file(str(output), target_nodes=["stararm_calibration_mapping"])
            context = rclpy.context.Context()
            rclpy.init(args=["--ros-args", "--params-file", str(output)], context=context)
            rclpy.shutdown(context=context)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=15)
            node.destroy_node()
            rclpy.shutdown()


def test_closed_input_does_not_save_partial_file(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    output = tmp_path / "incomplete.yaml"
    config = tmp_path / "capture.yaml"
    config.write_text(yaml.safe_dump({"stararm_calibration_capture": {"ros__parameters": {
        "leader": {"id": "test_leader"},
        "follower": {"id": "test_follower", "type": "stararm"}, "output_file": str(output),
    }}}))
    result = subprocess.run(
        ["ros2", "run", "stararm_calibration", "capture",
         "--ros-args", "--params-file", str(config)],
        input="", capture_output=True, text=True, timeout=15)
    assert result.returncode != 0
    assert "Interactive input closed" in result.stderr
    assert not output.exists()


def test_interrupt_does_not_save_partial_file(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    output = tmp_path / "interrupted.yaml"
    config = tmp_path / "capture.yaml"
    config.write_text(yaml.safe_dump({"stararm_calibration_capture": {"ros__parameters": {
        "leader": {"id": "test_leader"},
        "follower": {"id": "test_follower", "type": "stararm"}, "output_file": str(output),
    }}}))
    log_path = tmp_path / "capture.log"
    with log_path.open("w") as log:
        process = subprocess.Popen(
            [str(Path(get_package_prefix("stararm_calibration")) / "lib" /
                 "stararm_calibration" / "capture"),
             "--ros-args", "--params-file", str(config)],
            stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, text=True)
        try:
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline and "Press Enter to capture A" not in log_path.read_text():
                assert process.poll() is None, log_path.read_text()
                time.sleep(0.05)
            assert "Press Enter to capture A" in log_path.read_text()
            process.send_signal(signal.SIGINT)
            process.wait(timeout=15)
            assert "Calibration interrupted." in log_path.read_text()
            assert not output.exists()
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=10)
