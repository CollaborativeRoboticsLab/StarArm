import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter import parameter_dict_from_yaml_file
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import Image, JointState
import yaml
from launch import LaunchContext


def test_raw_recording_and_camera_labels(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    bag = tmp_path / "bag"
    config = tmp_path / "rosbag.yaml"
    config.write_text(yaml.safe_dump({"rosbag2_recorder": {"ros__parameters": {
        "output": str(bag), "leader_topic": "/test/leader", "follower_topic": "/test/follower",
        "gripper_topic": "/test/gripper", "camera1_topic": "/test/camera1",
        "camera1_label": "topview", "camera2_topic": "/test/camera2",
        "camera2_label": "gripperview",
    }}}))
    rclpy.init()
    node = rclpy.create_node("raw_recording_publisher")
    publishers = {
        topic: node.create_publisher(
            Image if "camera" in topic else JointState, topic, qos_profile_sensor_data)
        for topic in ("/test/leader", "/test/follower", "/test/gripper",
                      "/test/camera1", "/test/camera2")
    }
    log_path = tmp_path / "rosbag.log"
    with log_path.open("w") as log:
        process = subprocess.Popen(
            ["ros2", "launch", "stararm_bag_recorder", "record.launch.py", f"config:={config}"],
            stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline and not all(
                    publisher.get_subscription_count() for publisher in publishers.values()):
                assert process.poll() is None, log_path.read_text()
                rclpy.spin_once(node, timeout_sec=0.1)
            assert all(publisher.get_subscription_count() for publisher in publishers.values()), (
                log_path.read_text())
            for _ in range(20):
                for topic, publisher in publishers.items():
                    publisher.publish(Image() if "camera" in topic else JointState())
                rclpy.spin_once(node, timeout_sec=0.02)
            process.send_signal(signal.SIGINT)
            process.wait(timeout=30)
            assert process.returncode == 0, log_path.read_text()
            metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
            assert metadata["custom_data"]["camera1_label"] == "topview"
            assert metadata["custom_data"]["camera2_label"] == "gripperview"
            assert metadata["custom_data"]["camera2_topic"] == "/test/camera2"
            reader = SequentialReader()
            reader.open(StorageOptions(uri=str(bag)), ConverterOptions("", ""))
            topics = set()
            while reader.has_next():
                topic, _, _ = reader.read_next()
                topics.add(topic)
            assert topics == set(publishers)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=30)
            node.destroy_node()
            rclpy.shutdown()


def test_humble_cli_uses_positional_topics_and_metadata_sidecar(tmp_path, monkeypatch):
    module_path = Path(__file__).parents[1] / "launch" / "record.launch.py"
    spec = importlib.util.spec_from_file_location("raw_bag_launch", module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    bag = tmp_path / "humble_bag"
    config = tmp_path / "rosbag.yaml"
    config.write_text(yaml.safe_dump({"rosbag2_recorder": {"ros__parameters": {
        "output": str(bag), "leader_topic": "/test/leader", "follower_topic": "/test/follower",
        "gripper_topic": "/test/gripper", "camera1_topic": "/test/camera1",
        "camera1_label": "topview", "camera2_topic": "/test/camera2",
        "camera2_label": "sideview",
    }}}))
    monkeypatch.setattr(module.subprocess, "run", lambda *args, **kwargs:
                        subprocess.CompletedProcess(args[0], 0, stdout="usage: record [topics]"))
    context = LaunchContext()
    context.launch_configurations["config"] = str(config)
    actions = module.start_recording(context)
    command = [part[0].perform(context) for part in actions[0].cmd]
    assert "--topics" not in command
    assert "--custom-data" not in command
    assert command[-5:] == [
        "/test/leader", "/test/follower", "/test/gripper", "/test/camera1", "/test/camera2"]
    sidecar = yaml.safe_load((tmp_path / "humble_bag.sources.yaml").read_text())
    assert sidecar["camera2_label"] == "sideview"
    assert sidecar["camera2_topic"] == "/test/camera2"


def test_default_config_is_ros_parameter_yaml():
    path = Path(__file__).parents[1] / "config" / "rosbag.yaml"
    context = rclpy.context.Context()
    rclpy.init(args=["--ros-args", "--params-file", str(path)], context=context)
    try:
        values = parameter_dict_from_yaml_file(str(path), target_nodes=["rosbag2_recorder"])
        assert values["camera1_label"].value.string_value == "topview"
        assert values["camera2_label"].value.string_value == "sideview"
    finally:
        rclpy.shutdown(context=context)
