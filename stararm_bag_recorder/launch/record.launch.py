from pathlib import Path
import re
import subprocess

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from rclpy.parameter import Parameter, parameter_dict_from_yaml_file


def start_recording(context):
    config_path = LaunchConfiguration("config").perform(context)
    parameters = parameter_dict_from_yaml_file(config_path, target_nodes=["rosbag2_recorder"])
    config = {name: Parameter.from_parameter_msg(value).value for name, value in parameters.items()}
    keys = ("output", "leader_topic", "follower_topic", "gripper_topic",
            "camera1_topic", "camera1_label", "camera2_topic", "camera2_label")
    if not isinstance(config, dict) or set(config) != set(keys):
        raise ValueError(f"Expected rosbag configuration keys: {', '.join(keys)}")
    if any(not isinstance(config[key], str) or not config[key].strip() for key in keys):
        raise ValueError("Every rosbag configuration value must be a non-empty string")
    labels = [config["camera1_label"], config["camera2_label"]]
    if any(not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]*", label) for label in labels) or labels[0] == labels[1]:
        raise ValueError("Camera labels must be distinct alphanumeric identifiers")
    if Path(config["output"]).expanduser().exists():
        raise ValueError("Rosbag output already exists; choose a new output directory")
    topics = [config[key] for key in (
        "leader_topic", "follower_topic", "gripper_topic", "camera1_topic", "camera2_topic")]
    if len(set(topics)) != len(topics):
        raise ValueError("Rosbag topic names must be distinct")
    help_text = subprocess.run(
        ["ros2", "bag", "record", "--help"], check=True, capture_output=True, text=True).stdout
    output = Path(config["output"]).expanduser()
    cmd = ["ros2", "bag", "record", "-o", str(output)]
    cmd.extend(["--topics", *topics] if "--topics " in help_text else topics)
    camera_metadata = {key: config[key] for key in (
        "camera1_label", "camera1_topic", "camera2_label", "camera2_topic")}
    if "--custom-data " in help_text:
        cmd.extend(["--custom-data", *(f"{key}={value}" for key, value in camera_metadata.items())])
    else:
        sidecar = Path(f"{output}.sources.yaml")
        with sidecar.open("x", encoding="utf-8") as file:
            yaml.safe_dump(camera_metadata, file)
    recorder = ExecuteProcess(cmd=cmd, output="screen")
    return [recorder, RegisterEventHandler(OnProcessExit(
        target_action=recorder, on_exit=[Shutdown(reason="Rosbag recorder exited")]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=PathJoinSubstitution([
                FindPackageShare("stararm_bag_recorder"), "config", "rosbag.yaml"]),
            description="YAML file describing output, topics, and camera labels",
        ),
        OpaqueFunction(function=start_recording),
    ])
