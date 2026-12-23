import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import JointState
from stararm_msgs.msg import SetAngle


def test_record_joint_state(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    bag_path = tmp_path / "recording"
    log_path = tmp_path / "recorder.log"
    rclpy.init()
    node = rclpy.create_node("recorder_test")
    publisher = node.create_publisher(JointState, "joint_states", 10)
    with log_path.open("w") as log:
        process = subprocess.Popen(
            ["ros2", "run", "stararm_bag_recorder", "bag_recorder",
             "--ros-args", "-p", f"dataset:={bag_path}"],
            stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, text=True)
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

            wait_for(lambda: publisher.get_subscription_count() > 0)
            process.stdin.write("\n")
            process.stdin.flush()
            wait_for(lambda: "Recording started!" in log_path.read_text())
            sample = JointState()
            sample.name = ["joint1", "joint7_left"]
            sample.position = [math.pi / 2, -math.pi / 4]
            for _ in range(10):
                publisher.publish(sample)
                rclpy.spin_once(node, timeout_sec=0.1)
            time.sleep(0.5)
            process.stdin.write("\n")
            process.stdin.flush()
            process.wait(timeout=15)
            assert process.returncode == 0, log_path.read_text()

            reader = SequentialReader()
            reader.open(StorageOptions(uri=str(bag_path)), ConverterOptions("", ""))
            topics = reader.get_all_topics_and_types()
            assert [(topic.name, topic.type, topic.serialization_format) for topic in topics] == [
                ("set_angle_topic", "stararm_msgs/msg/SetAngle", "cdr")]
            assert reader.has_next()
            topic, data, _ = reader.read_next()
            recorded = deserialize_message(data, SetAngle)
            assert topic == "set_angle_topic"
            assert list(recorded.servo_id) == [0, 6]
            assert list(recorded.time) == [200, 200]
            assert math.isclose(recorded.target_angle[0], 90.0, abs_tol=0.001)
            assert math.isclose(recorded.target_angle[1], -45.0, abs_tol=0.001)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()
