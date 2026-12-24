"""Capture paired feedback without sending robot commands."""

import math
import os
from pathlib import Path
import tempfile
import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import yaml


@dataclass(frozen=True)
class Observation:
    leader: float
    follower: float
    leader_stamp_ns: int
    follower_stamp_ns: int
    follower_status: int


def fit_mapping(first, second, min_leader_span, min_follower_span):
    dx = second.leader - first.leader
    dy = second.follower - first.follower
    if not math.isfinite(dx) or abs(dx) < min_leader_span:
        raise ValueError("Leader positions are too close for a mapping")
    if not math.isfinite(dy) or abs(dy) < min_follower_span:
        raise ValueError("Follower positions are too close for a mapping")
    scale = dy / dx
    offset = first.follower - scale * first.leader
    if not math.isfinite(scale) or not math.isfinite(offset):
        raise ValueError("Mapping coefficients are not finite")
    return scale, offset


def joint_position(msg, name):
    if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
        raise ValueError("Joint state has invalid names or positions")
    try:
        index = msg.name.index(name)
    except ValueError as exc:
        raise ValueError(f"Joint {name!r} is missing from feedback") from exc
    value = float(msg.position[index])
    if not math.isfinite(value):
        raise ValueError(f"Joint {name!r} is not finite")
    return value


def message_stamp_ns(msg):
    stamp = msg.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def write_mapping(path, parameters):
    path = Path(path).expanduser()
    if path.exists():
        raise FileExistsError(f"Calibration file already exists: {path}")
    document = {"stararm_calibration_mapping": {"ros__parameters": parameters}}
    temp_path = None
    try:
        with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", dir=path.parent, delete=False) as file:
            temp_path = Path(file.name)
            yaml.safe_dump(document, file, sort_keys=False)
            file.flush()
            os.fsync(file.fileno())
        os.link(temp_path, path)
    finally:
        if temp_path is not None:
            temp_path.unlink()


class CalibrationCapture(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__("stararm_calibration_capture", parameter_overrides=parameter_overrides)
        defaults = {
            "leader.id": "",
            "follower.id": "",
            "follower.type": "rebotarm",
            "leader.joint_states_topic": "/stararm/leader/joint_states",
            "follower.joint_states_topic": "/rebotarm/joint_states",
            "follower.gripper_topic": "/rebotarm/gripper/state",
            "leader.arm_joints": [f"joint{i}" for i in range(1, 7)],
            "follower.arm_joints": [f"joint{i}" for i in range(1, 7)],
            "leader.gripper_joint": "joint7_left",
            "follower.gripper_joint": "gripper",
            "output_file": "./src/StarArm/stararm_calibration/calibrations/leader_to_follower.yaml",
            "sample_wait_s": 2.0,
            "max_age_s": 1.0,
            "max_stamp_skew_s": 0.1,
            "min_leader_span": 0.000001,
            "min_follower_span": 0.000001,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.settings = {name: self.get_parameter(name).value for name in defaults}
        self._validate_settings()
        self.lock = threading.Lock()
        self.latest = {}
        self.subscriptions_ = [
            self.create_subscription(
                JointState, self.settings[f"{name}.joint_states_topic"],
                lambda msg, stream=name: self._receive(stream, msg), qos_profile_sensor_data)
            for name in ("leader", "follower")
        ]
        if self.settings["follower.type"] == "rebotarm":
            try:
                from rebotarm_msgs.msg import JointMotorState
            except ModuleNotFoundError as exc:
                if exc.name not in ("rebotarm_msgs", "rebotarm_msgs.msg"):
                    raise
                raise RuntimeError(
                    "rebotarm_msgs must be built and sourced for raw reBot gripper feedback"
                ) from exc
            self.subscriptions_.append(self.create_subscription(
                JointMotorState, self.settings["follower.gripper_topic"],
                lambda msg: self._receive("gripper", msg), qos_profile_sensor_data))
        self.get_logger().warn(
            "Read-only capture: no motors are commanded; mappings are not hardware validated")

    def _validate_settings(self):
        s = self.settings
        string_keys = ("leader.id", "follower.id", "leader.joint_states_topic",
                       "follower.joint_states_topic", "follower.gripper_topic",
                       "leader.gripper_joint", "follower.gripper_joint", "output_file")
        if any(not isinstance(s[key], str) or not s[key].strip() for key in string_keys):
            raise ValueError("IDs, topics, gripper joint names and output_file must be non-empty")
        if s["leader.id"] == s["follower.id"]:
            raise ValueError("leader.id and follower.id must be distinct")
        if s["follower.type"] not in ("rebotarm", "stararm"):
            raise ValueError("follower.type must be rebotarm or stararm")
        topics = [s["leader.joint_states_topic"], s["follower.joint_states_topic"]]
        if s["follower.type"] == "rebotarm":
            topics.append(s["follower.gripper_topic"])
        if len(set(topics)) != len(topics):
            raise ValueError("Feedback topics must be distinct")
        leader = s["leader.arm_joints"]
        follower = s["follower.arm_joints"]
        if (not leader or len(leader) != len(follower)
                or any(not isinstance(name, str) or not name.strip()
                       for name in (*leader, *follower))
                or len(set(leader)) != len(leader) or len(set(follower)) != len(follower)
                or s["leader.gripper_joint"] in leader
                or s["follower.gripper_joint"] in follower):
            raise ValueError("Arm joint lists must be non-empty, paired and unique, excluding grippers")
        for key in ("sample_wait_s", "max_age_s", "max_stamp_skew_s",
                    "min_leader_span", "min_follower_span"):
            if not isinstance(s[key], (float, int)) or not math.isfinite(s[key]) or s[key] <= 0:
                raise ValueError(f"{key} must be positive and finite")
        path = Path(s["output_file"]).expanduser()
        if path.exists():
            raise ValueError(f"Calibration file already exists: {path}")
        if not path.parent.is_dir():
            raise ValueError(f"Calibration output directory does not exist: {path.parent}")

    def _receive(self, stream, msg):
        with self.lock:
            self.latest[stream] = (msg, time.monotonic())

    def snapshot(self, leader_joint, follower_joint, raw_gripper, after):
        target_stream = "gripper" if raw_gripper else "follower"
        with self.lock:
            leader = self.latest.get("leader")
            follower = self.latest.get(target_stream)
        if leader is None or follower is None:
            raise ValueError("Waiting for both feedback streams")
        now = time.monotonic()
        if any(received <= after for _, received in (leader, follower)):
            raise ValueError("Waiting for new feedback after the capture request")
        if any(now - received > self.settings["max_age_s"] for _, received in (leader, follower)):
            raise ValueError("Feedback arrived too long ago")
        leader_msg, follower_msg = leader[0], follower[0]
        stamps = (message_stamp_ns(leader_msg), message_stamp_ns(follower_msg))
        if min(stamps) <= 0:
            raise ValueError("Feedback must have nonzero ROS timestamps")
        now_ns = self.get_clock().now().nanoseconds
        if any(abs(now_ns - stamp) > self.settings["max_age_s"] * 1e9 for stamp in stamps):
            raise ValueError("Feedback timestamps are stale or use a different clock")
        if abs(stamps[0] - stamps[1]) > self.settings["max_stamp_skew_s"] * 1e9:
            raise ValueError("Feedback timestamps exceed max_stamp_skew_s")
        leader_value = joint_position(leader_msg, leader_joint)
        if raw_gripper:
            if follower_msg.joint_name != follower_joint:
                raise ValueError(f"Raw gripper feedback is not for {follower_joint!r}")
            follower_value = float(follower_msg.position)
            status = int(follower_msg.status_code)
        else:
            follower_value = joint_position(follower_msg, follower_joint)
            status = -1
        if not math.isfinite(follower_value):
            raise ValueError("Follower feedback is not finite")
        return Observation(leader_value, follower_value, stamps[0], stamps[1], status)

    def wait_for_snapshot(self, leader_joint, follower_joint, raw_gripper):
        after = time.monotonic()
        deadline = after + self.settings["sample_wait_s"]
        reason = "Waiting for feedback"
        while time.monotonic() < deadline:
            try:
                return self.snapshot(leader_joint, follower_joint, raw_gripper, after)
            except ValueError as exc:
                reason = str(exc)
            time.sleep(0.01)
        raise ValueError(f"Could not capture feedback: {reason}")

    def capture(self):
        s = self.settings
        leader_joints = [*s["leader.arm_joints"], s["leader.gripper_joint"]]
        follower_joints = [*s["follower.arm_joints"], s["follower.gripper_joint"]]
        records = []
        for index, (leader_joint, follower_joint) in enumerate(zip(leader_joints, follower_joints)):
            raw_gripper = s["follower.type"] == "rebotarm" and index == len(leader_joints) - 1
            first = None
            for label in ("A", "B"):
                while True:
                    print(
                        f"Press Enter to capture {label} for {leader_joint} -> {follower_joint}.",
                        flush=True)
                    input()
                    try:
                        observation = self.wait_for_snapshot(leader_joint, follower_joint, raw_gripper)
                        if first is not None:
                            scale, offset = fit_mapping(
                                first, observation, s["min_leader_span"], s["min_follower_span"])
                    except ValueError as exc:
                        print(f"Capture rejected: {exc}", flush=True)
                        continue
                    print(
                        f"Captured {label} for {leader_joint}. "
                        f"Leader={observation.leader:.9g}, follower={observation.follower:.9g}",
                        flush=True)
                    if first is None:
                        first = observation
                    else:
                        records.append((first, observation, scale, offset))
                    break
        raw_gripper = s["follower.type"] == "rebotarm"
        parameters = {
            "schema_version": 1,
            "mapping_model": "follower = scale * leader + offset",
            "hardware_validated": False,
            "captured_at_utc": datetime.now(timezone.utc).isoformat(),
            "leader_id": s["leader.id"],
            "follower_id": s["follower.id"],
            "follower_type": s["follower.type"],
            "leader_topic": s["leader.joint_states_topic"],
            "follower_topic": s["follower.joint_states_topic"],
            "gripper_topic": (s["follower.gripper_topic"] if raw_gripper
                              else s["follower.joint_states_topic"]),
            "max_age_s": s["max_age_s"],
            "max_stamp_skew_s": s["max_stamp_skew_s"],
            "min_leader_span": s["min_leader_span"],
            "min_follower_span": s["min_follower_span"],
            "leader_joints": leader_joints,
            "follower_joints": follower_joints,
            "leader_units": ["radians"] * len(records),
            "follower_units": ["radians"] * (len(records) - 1)
                              + ["native_motor_position" if raw_gripper else "radians"],
            "follower_sources": ["joint_state"] * (len(records) - 1)
                                + ["gripper_motor_state" if raw_gripper else "joint_state"],
            "leader_reference_a": [r[0].leader for r in records],
            "leader_reference_b": [r[1].leader for r in records],
            "follower_reference_a": [r[0].follower for r in records],
            "follower_reference_b": [r[1].follower for r in records],
            "leader_stamp_a_ns": [r[0].leader_stamp_ns for r in records],
            "leader_stamp_b_ns": [r[1].leader_stamp_ns for r in records],
            "follower_stamp_a_ns": [r[0].follower_stamp_ns for r in records],
            "follower_stamp_b_ns": [r[1].follower_stamp_ns for r in records],
            "follower_status_a": [r[0].follower_status for r in records],
            "follower_status_b": [r[1].follower_status for r in records],
            "scales": [r[2] for r in records],
            "offsets": [r[3] for r in records],
        }
        print("Unvalidated mapping coefficients:", flush=True)
        for leader_joint, follower_joint, (_, _, scale, offset) in zip(
                leader_joints, follower_joints, records):
            print(f"  {leader_joint} -> {follower_joint}: scale={scale:.9g}, offset={offset:.9g}",
                  flush=True)
        print("Type SAVE to write this mapping; anything else cancels.", flush=True)
        if input().strip() != "SAVE":
            print("Capture cancelled; no file was saved.", flush=True)
            return
        write_mapping(s["output_file"], parameters)
        print(f"Saved unvalidated mapping to {s['output_file']}", flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = None
    thread = None
    try:
        node = CalibrationCapture()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin)
        thread.start()
        node.capture()
    except KeyboardInterrupt:
        print("Calibration interrupted.", flush=True)
    except EOFError as exc:
        raise RuntimeError("Interactive input closed; no calibration file was saved") from exc
    finally:
        if executor is not None:
            executor.shutdown()
        if thread is not None:
            thread.join()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
