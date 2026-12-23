"""Record synchronized robot observations without inventing actions."""

import json
import math
import re
import time
from pathlib import Path

import numpy as np
import rclpy
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState


STREAMS = ("leader", "follower", "camera1", "camera2")


def image_to_rgb(msg):
    channels_by_encoding = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}
    channels = channels_by_encoding.get(msg.encoding.lower())
    if channels is None:
        raise ValueError(f"Unsupported image encoding: {msg.encoding}")
    if msg.width <= 0 or msg.height <= 0 or msg.step < msg.width * channels:
        raise ValueError("Invalid image dimensions or row stride")
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if data.size != msg.height * msg.step:
        raise ValueError("Image data size does not match height and stride")
    image = data.reshape(msg.height, msg.step)[:, :msg.width * channels]
    image = image.reshape(msg.height, msg.width, channels)
    if channels == 1:
        return np.repeat(image, 3, axis=2)
    if msg.encoding.lower() in ("bgr8", "bgra8"):
        return image[:, :, [2, 1, 0]].copy()
    return image[:, :, :3].copy()


def joint_observations(msg):
    if (not msg.name or len(msg.name) != len(msg.position)
            or len(set(msg.name)) != len(msg.name)):
        raise ValueError("Joint state must contain unique names and matching positions")
    fields = {}
    for field in ("position", "velocity", "effort"):
        raw = getattr(msg, field)
        if not raw:
            continue
        if len(raw) != len(msg.name):
            raise ValueError(f"Joint state {field} must match joint names")
        values = np.asarray(raw, dtype=np.float32)
        if not np.all(np.isfinite(values)):
            raise ValueError(f"Joint state {field} must be finite")
        fields[field] = values
    return list(msg.name), fields


def stamp_ns(msg):
    stamp = msg.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class ObservationRecorder(Node):
    def __init__(self):
        super().__init__("stararm_lerobot_recorder")
        defaults = {
            "dataset_root": "./stararm_lerobot_dataset",
            "repo_id": "stararm/observations",
            "task": "Robot observation",
            "fps": 10,
            "max_age_s": 2.0,
            "leader_topic": "/stararm/leader/joint_states",
            "follower_topic": "/rebotarm/joint_states",
            "camera1_topic": "/camera/topview/image_raw",
            "camera1_label": "topview",
            "camera2_topic": "/camera/sideview/image_raw",
            "camera2_label": "sideview",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.settings = {name: self.get_parameter(name).value for name in defaults}
        self._validate_settings()
        self.latest = {}
        self.counts = {name: 0 for name in STREAMS}
        self.last_counts = None
        self.dataset = None
        self.frame_count = 0
        self.failure = None
        self.joint_names = {}
        self.joint_fields = {}
        self.image_shapes = {}
        self.subscriptions_ = []
        for name in STREAMS:
            msg_type = Image if name.startswith("camera") else JointState
            self.subscriptions_.append(self.create_subscription(
                msg_type, self.settings[f"{name}_topic"],
                lambda msg, stream=name: self._receive(stream, msg),
                qos_profile_sensor_data))
        self.timer = self.create_timer(1.0 / self.settings["fps"], self._sample)
        self.get_logger().info("Waiting for all four observation streams; no actions are recorded")

    def _validate_settings(self):
        s = self.settings
        if not isinstance(s["fps"], int) or isinstance(s["fps"], bool) or s["fps"] <= 0:
            raise ValueError("fps must be a positive integer")
        if not math.isfinite(s["max_age_s"]) or s["max_age_s"] <= 0:
            raise ValueError("max_age_s must be positive and finite")
        for name in ("dataset_root", "repo_id", "task", *(f"{stream}_topic" for stream in STREAMS)):
            if not isinstance(s[name], str) or not s[name].strip():
                raise ValueError(f"{name} must not be empty")
        if Path(s["dataset_root"]).expanduser().exists():
            raise ValueError("dataset_root already exists; choose a new dataset directory")
        labels = [s["camera1_label"], s["camera2_label"]]
        if any(not isinstance(label, str) or not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]*", label)
               for label in labels) or labels[0] == labels[1]:
            raise ValueError("Camera labels must be distinct alphanumeric identifiers")
        topics = [s[f"{stream}_topic"] for stream in STREAMS]
        if len(set(topics)) != len(topics):
            raise ValueError("Each observation stream must use a distinct topic")

    def _receive(self, name, msg):
        self.counts[name] += 1
        self.latest[name] = (msg, time.monotonic())

    def _sample(self):
        now = time.monotonic()
        missing = [name for name in STREAMS if name not in self.latest]
        if missing:
            return
        try:
            stale = [name for name in STREAMS
                     if now - self.latest[name][1] > self.settings["max_age_s"]]
            if stale:
                raise ValueError(f"Stale streams: {', '.join(stale)}")
            if self.last_counts is not None:
                unchanged = [name for name in STREAMS
                             if self.counts[name] == self.last_counts[name]]
                if unchanged:
                    raise ValueError(f"No new sample since last frame: {', '.join(unchanged)}")
            messages = {name: self.latest[name][0] for name in STREAMS}
            stamps = {name: stamp_ns(msg) for name, msg in messages.items()}
            if max(stamps.values()) - min(stamps.values()) > self.settings["max_age_s"] * 1e9:
                raise ValueError("Source timestamps exceed max_age_s synchronization tolerance")
            joints = {name: joint_observations(messages[name]) for name in ("leader", "follower")}
            images = {name: image_to_rgb(messages[name]) for name in ("camera1", "camera2")}
            if self.dataset is None:
                self._create_dataset(joints, images)
            frame = {"task": self.settings["task"]}
            for name, (names, fields) in joints.items():
                if names != self.joint_names[name]:
                    raise ValueError(f"{name} joint names or ordering changed")
                if set(fields) != self.joint_fields[name]:
                    raise ValueError(f"{name} available joint fields changed")
                for field, values in fields.items():
                    frame[f"observation.{name}.{field}"] = values
            for name, image in images.items():
                if image.shape != self.image_shapes[name]:
                    raise ValueError(f"{name} image dimensions changed")
                frame[f"observation.images.{self.settings[f'{name}_label']}"] = image
            for name, stamp in stamps.items():
                frame[f"observation.source_timestamp_ns.{name}"] = np.array([stamp], dtype=np.int64)
            self.dataset.add_frame(frame)
            self.frame_count += 1
            self.last_counts = self.counts.copy()
        except (ValueError, RuntimeError, OSError) as exc:
            self.failure = str(exc)
            self.get_logger().error(f"Stopping recording: {exc}")
            self.timer.cancel()
            rclpy.shutdown()

    def _create_dataset(self, joints, images):
        features = {}
        for name, (names, fields) in joints.items():
            self.joint_names[name] = names
            self.joint_fields[name] = set(fields)
            for field, values in fields.items():
                features[f"observation.{name}.{field}"] = {
                    "dtype": "float32", "shape": values.shape, "names": names}
        for name, image in images.items():
            self.image_shapes[name] = image.shape
            features[f"observation.images.{self.settings[f'{name}_label']}"] = {
                "dtype": "image", "shape": image.shape, "names": ["height", "width", "channels"]}
        for name in STREAMS:
            features[f"observation.source_timestamp_ns.{name}"] = {
                "dtype": "int64", "shape": (1,), "names": [name]}
        root = Path(self.settings["dataset_root"]).expanduser()
        self.dataset = LeRobotDataset.create(
            repo_id=self.settings["repo_id"], root=root, fps=self.settings["fps"],
            features=features, robot_type="stararm_rebotarm", use_videos=False)
        metadata = {
            "topics": {name: self.settings[f"{name}_topic"] for name in STREAMS},
            "camera_labels": {name: self.settings[f"{name}_label"]
                              for name in ("camera1", "camera2")},
            "action": None,
            "max_age_s": self.settings["max_age_s"],
        }
        (root / "source_metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
        self.get_logger().info(f"Recording observations to {root}")

    def finish(self):
        if self.dataset is not None:
            try:
                if self.frame_count:
                    self.dataset.save_episode()
            finally:
                self.dataset.finalize()
            self.get_logger().info(f"Saved {self.frame_count} frames")
        else:
            self.get_logger().warning("No complete episode was recorded")


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ObservationRecorder()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        if node.failure:
            raise RuntimeError(node.failure)
    finally:
        if node is not None:
            try:
                node.finish()
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
