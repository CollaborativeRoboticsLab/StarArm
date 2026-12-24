import math
from pathlib import Path
import time

import pytest
import rclpy
from rclpy.parameter import parameter_dict_from_yaml_file
from sensor_msgs.msg import JointState
import yaml

from stararm_calibration.capture import CalibrationCapture, Observation, fit_mapping, write_mapping


def test_default_config_is_ros_parameter_yaml():
    path = Path(__file__).parents[1] / "config" / "capture.yaml"
    context = rclpy.context.Context()
    rclpy.init(args=["--ros-args", "--params-file", str(path)], context=context)
    try:
        params = parameter_dict_from_yaml_file(str(path), target_nodes=["stararm_calibration_capture"])
        assert params["follower.type"].value.string_value == "rebotarm"
        assert params["leader.id"].value.string_value
        assert params["leader.joint_states_topic"].value.string_value == "/stararm/leader/joint_states"
    finally:
        rclpy.shutdown(context=context)


def observation(leader, follower):
    return Observation(leader, follower, 1, 1, -1)


def test_fit_mapping_with_reverse_direction():
    scale, offset = fit_mapping(observation(1.0, 4.0), observation(2.0, 2.0), 0.01, 0.01)
    assert scale == pytest.approx(-2.0)
    assert offset == pytest.approx(6.0)


@pytest.mark.parametrize("first,second", [
    (observation(1.0, 1.0), observation(1.0, 2.0)),
    (observation(1.0, 1.0), observation(2.0, 1.0)),
    (observation(math.nan, 1.0), observation(2.0, 2.0)),
])
def test_fit_mapping_rejects_degenerate_samples(first, second):
    with pytest.raises(ValueError):
        fit_mapping(first, second, 0.01, 0.01)


def test_save_is_ros_parameter_yaml_and_never_overwrites(tmp_path):
    path = tmp_path / "mapping.yaml"
    write_mapping(path, {"hardware_validated": False, "scales": [-2.0]})
    assert yaml.safe_load(path.read_text()) == {
        "stararm_calibration_mapping": {
            "ros__parameters": {"hardware_validated": False, "scales": [-2.0]}}}
    with pytest.raises(FileExistsError):
        write_mapping(path, {"hardware_validated": True})
    assert not yaml.safe_load(path.read_text())[
        "stararm_calibration_mapping"]["ros__parameters"]["hardware_validated"]


def test_snapshot_rejects_stale_skewed_and_missing_feedback(tmp_path):
    rclpy.init(args=["--ros-args", "-p", "leader.id:=leader", "-p", "follower.id:=follower",
                     "-p", "follower.type:=stararm", "-p", f"output_file:={tmp_path / 'map.yaml'}"])
    node = CalibrationCapture()
    try:
        marker = time.monotonic()
        leader = JointState()
        leader.name = ["joint1"]
        leader.position = [1.0]
        leader.header.stamp = node.get_clock().now().to_msg()
        follower = JointState()
        follower.name = ["joint1"]
        follower.position = [2.0]
        follower.header.stamp = leader.header.stamp
        node._receive("leader", leader)
        node._receive("follower", follower)
        assert node.snapshot("joint1", "joint1", False, marker).follower == 2.0
        with pytest.raises(ValueError, match="new feedback"):
            node.snapshot("joint1", "joint1", False, time.monotonic() + 1)
        follower.header.stamp = rclpy.time.Time(
            nanoseconds=node.get_clock().now().nanoseconds - 500_000_000).to_msg()
        with pytest.raises(ValueError, match="max_stamp_skew"):
            node.snapshot("joint1", "joint1", False, marker)
        follower.header.stamp = rclpy.time.Time(
            nanoseconds=node.get_clock().now().nanoseconds - 2_000_000_000).to_msg()
        with pytest.raises(ValueError, match="timestamps are stale"):
            node.snapshot("joint1", "joint1", False, marker)
        follower.header.stamp = node.get_clock().now().to_msg()
        follower.name = ["different_joint"]
        with pytest.raises(ValueError, match="missing"):
            node.snapshot("joint1", "joint1", False, marker)
    finally:
        node.destroy_node()
        rclpy.shutdown()
