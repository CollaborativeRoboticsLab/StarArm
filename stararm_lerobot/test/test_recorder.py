import json
from pathlib import Path

import numpy as np
import pyarrow.parquet as pq
import pytest
import rclpy
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from rclpy.parameter import parameter_dict_from_yaml_file
from sensor_msgs.msg import Image, JointState

from stararm_lerobot.recorder import ObservationRecorder, image_to_rgb


def test_default_config_is_ros_parameter_yaml():
    path = Path(__file__).parents[1] / "config" / "lerobot.yaml"
    context = rclpy.context.Context()
    rclpy.init(args=["--ros-args", "--params-file", str(path)], context=context)
    try:
        params = parameter_dict_from_yaml_file(str(path), target_nodes=["stararm_lerobot_recorder"])
        assert params["fps"].value.integer_value == 10
    finally:
        rclpy.shutdown(context=context)


def image(encoding="rgb8"):
    msg = Image()
    msg.header.stamp.sec = 1
    msg.width = 16
    msg.height = 16
    msg.encoding = encoding
    msg.step = 16 * 3 + 2
    msg.data = bytes([1, 2, 3] * 16 + [0, 0]) * 16
    return msg


def joint(name, value):
    msg = JointState()
    msg.header.stamp.sec = 1
    msg.name = [name]
    msg.position = [value]
    if name == "follower_joint":
        msg.velocity = [value * 2]
        msg.effort = [value * 3]
    return msg


def test_image_conversion_and_invalid_stride():
    converted = image_to_rgb(image("bgr8"))
    assert converted.shape == (16, 16, 3)
    assert converted[0, 0].tolist() == [3, 2, 1]
    msg = image()
    msg.step = 1
    with pytest.raises(ValueError, match="stride"):
        image_to_rgb(msg)


@pytest.mark.parametrize("samples", [(0.25,), (0.25, 0.5)])
def test_episode_and_missing_fresh_sample(tmp_path, samples):
    root = tmp_path / "dataset"
    rclpy.init(args=["--ros-args", "-p", f"dataset_root:={root}"])
    node = ObservationRecorder()
    try:
        for value in samples:
            node._receive("leader", joint("leader_joint", value))
            node._receive("follower", joint("follower_joint", -value))
            node._receive("camera1", image())
            node._receive("camera2", image())
            node._sample()
            assert node.failure is None
        node._sample()
        assert "No new sample" in node.failure
        node.finish()
        assert node.frame_count == len(samples)
        metadata = json.loads((root / "meta" / "info.json").read_text())
        assert "action" not in metadata["features"]
        assert "observation.images.topview" in metadata["features"]
        assert "observation.images.sideview" in metadata["features"]
        source = json.loads((root / "source_metadata.json").read_text())
        assert source["camera_labels"] == {"camera1": "topview", "camera2": "sideview"}
        table = pq.read_table(next((root / "data").rglob("*.parquet"))).to_pydict()
        assert np.allclose(np.array(table["observation.leader.position"]).flatten(), samples)
        assert np.allclose(np.array(table["observation.follower.position"]).flatten(),
                           [-value for value in samples])
        assert np.allclose(np.array(table["observation.follower.velocity"]).flatten(),
                           [-2 * value for value in samples])
        assert np.allclose(np.array(table["observation.follower.effort"]).flatten(),
                           [-3 * value for value in samples])
        assert np.array(table["observation.source_timestamp_ns.leader"]).flatten().tolist() == [
            1_000_000_000] * len(samples)
        loaded = LeRobotDataset(repo_id="stararm/observations", root=root)
        assert len(loaded) == len(samples)
        assert loaded[0]["observation.images.topview"].shape == (3, 16, 16)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
