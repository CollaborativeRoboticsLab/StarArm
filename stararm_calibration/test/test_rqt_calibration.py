import math
import os
import signal
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from python_qt_binding.QtCore import QObject
from python_qt_binding.QtWidgets import QApplication
from rclpy.parameter import parameter_dict_from_yaml_file
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import yaml

from stararm_calibration.capture import Observation
from stararm_calibration.rqt_calibration import (
    CalibrationPlugin, apply_mapping, compare_observations, load_parameters,
    validate_gui_settings,
)


def settings():
    return {
        "scales": [-1.0, 5.0], "offsets": [0.0, 0.0],
        "arm_tolerance_deg": 2.0, "gripper_tolerance": 0.1,
        "slider_range_deg": 180.0, "gripper_slider_range": 5.0,
    }


def test_comparison_respects_direction_tolerances_and_raw_gripper():
    values = [
        Observation(0.1, -0.1 + math.radians(1.0), 1, 1, -1),
        Observation(0.5, 2.3, 1, 1, 0),
    ]
    rows = compare_observations(values, settings(), rebot=True)
    assert rows[0]["delta"] == pytest.approx(-1)
    assert rows[0]["matched"]
    assert rows[1]["delta"] == pytest.approx(0.2)
    assert rows[1]["unit"] == "motor units"
    assert not rows[1]["matched"]


def test_gui_settings_reject_invalid_scales():
    invalid = settings()
    invalid["scales"] = [0.0, 1.0]
    with pytest.raises(ValueError, match="nonzero"):
        validate_gui_settings(invalid, 2)


def test_sourced_profiles_and_mapping_are_ros_parameters():
    root = Path(__file__).resolve().parents[2]
    profile_dir = root / "stararm_calibration" / "config"
    leader = load_parameters(str(profile_dir / "stararm_102ld.yaml"), "stararm_102ld_profile")
    follower = load_parameters(str(profile_dir / "rebotarm_601rs.yaml"), "rebotarm_601rs_profile")
    mapping = load_parameters(
        str(root / "stararm_ros" / "config" / "mapping_stararm102LD_rebot601rs.yaml"),
        "stararm_calibration_mapping")
    capture = load_parameters(str(profile_dir / "capture.yaml"), "stararm_calibration_capture")
    gui = load_parameters(str(profile_dir / "capture.yaml"), "stararm_calibration_gui")
    for profile in (leader, follower):
        assert profile["hardware_validated"] is False
        assert len(profile["joint_names"]) == len(profile["range_min"]) == len(profile["range_max"]) == 7
        assert all(low < high for low, high in zip(profile["range_min"], profile["range_max"]))
    result = apply_mapping(gui, mapping, capture)
    observations = [Observation(0.1, 0.0, 1, 1, 0)] * 7
    rows = compare_observations(observations, result, rebot=True)
    assert [row["mapped"] for row in rows] == pytest.approx(
        [math.degrees(0.1), math.degrees(0.1), -math.degrees(0.1),
         -math.degrees(0.1), -math.degrees(0.1), math.degrees(0.1), 0.6])
    assert mapping["hardware_validated"] is False
    capture["follower.arm_joints"] = list(reversed(capture["follower.arm_joints"]))
    with pytest.raises(ValueError, match="joint order"):
        apply_mapping(gui, mapping, capture)


class FakeContext(QObject):
    def __init__(self, path, mapping=None):
        super().__init__()
        self.path = str(path)
        self.mapping = mapping
        self.widget = None

    def argv(self):
        args = ["--config", self.path]
        if self.mapping is not None:
            args.extend(["--mapping", str(self.mapping)])
        return args

    def add_widget(self, widget):
        self.widget = widget


def test_live_gui_saves_only_matched_fresh_feedback(tmp_path, monkeypatch):
    JointMotorState = pytest.importorskip("rebotarm_msgs.msg").JointMotorState
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    output = tmp_path / "mapping.yaml"
    config = tmp_path / "config.yaml"
    profile = tmp_path / "profile.yaml"
    profile.write_text(yaml.safe_dump({"stararm_calibration_mapping": {"ros__parameters": {
        "source": "test", "source_url": "test", "hardware_validated": False,
        "follower_type": "rebotarm", "leader_joints": ["joint1", "joint7_left"],
        "follower_joints": ["joint1", "gripper"], "leader_units": "radians",
        "follower_units": "motor radians", "scales": [-1.0, 5.0], "offsets": [0.0, 0.0],
    }}}))
    default_settings = settings()
    default_settings["scales"] = [1.0, 1.0]
    config.write_text(yaml.safe_dump({
        "stararm_calibration_capture": {"ros__parameters": {
            "leader": {"id": "leader", "joint_states_topic": "/test/leader",
                       "arm_joints": ["joint1"], "gripper_joint": "joint7_left"},
            "follower": {"id": "rebot", "type": "rebotarm",
                         "joint_states_topic": "/test/follower", "gripper_topic": "/test/gripper",
                         "arm_joints": ["joint1"], "gripper_joint": "gripper"},
            "output_file": str(output),
            "max_age_s": 0.5, "max_stamp_skew_s": 0.1,
        }},
        "stararm_calibration_gui": {"ros__parameters": default_settings},
    }))
    app = QApplication.instance() or QApplication([])
    rclpy.init(args=[])
    node = rclpy.create_node("alignment_test_publisher")
    leader_pub = node.create_publisher(JointState, "/test/leader", qos_profile_sensor_data)
    follower_pub = node.create_publisher(JointState, "/test/follower", qos_profile_sensor_data)
    gripper_pub = node.create_publisher(JointMotorState, "/test/gripper", qos_profile_sensor_data)
    plugin = None
    try:
        context = FakeContext(config, profile)
        plugin = CalibrationPlugin(context)

        def publish(leader_value):
            stamp = node.get_clock().now().to_msg()
            leader = JointState()
            leader.header.stamp = stamp
            leader.name = ["joint1", "joint7_left"]
            leader.position = [leader_value, 0.5]
            follower = JointState()
            follower.header.stamp = stamp
            follower.name = ["joint1"]
            follower.position = [-0.1]
            gripper = JointMotorState()
            gripper.header.stamp = stamp
            gripper.joint_name = "gripper"
            gripper.position = 2.5
            leader_pub.publish(leader)
            follower_pub.publish(follower)
            gripper_pub.publish(gripper)
            app.processEvents()
            plugin.update_feedback()

        def wait_for(predicate, value):
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                publish(value)
                if predicate():
                    return
                time.sleep(0.02)
            raise AssertionError(plugin.status.text())

        wait_for(lambda: plugin.table.item(0, 6).text() == "Adjust", 0.3)
        assert not plugin.save_button.isEnabled()
        assert plugin.sliders[0].value() < 0
        wait_for(lambda: plugin.table.item(0, 6).text() == "Within tolerance", 0.1)
        assert not plugin.save_button.isEnabled()
        plugin.confirmation.setChecked(True)
        wait_for(lambda: plugin.save_button.isEnabled(), 0.1)
        assert plugin.sliders[0].value() == 0
        assert plugin.table.item(1, 4).text() == "+0.00 motor units"
        assert not plugin.sliders[0].isEnabled()
        assert not output.exists()
        plugin.save_button.click()
        data = yaml.safe_load(output.read_text())["stararm_calibration_mapping"]["ros__parameters"]
        assert data["hardware_validated"] is False
        assert data["leader_id"] == "leader"
        assert data["follower_id"] == "rebot"
        assert data["scales"] == [-1.0, 5.0]
        assert data["offsets"] == pytest.approx([0.0, 0.0])
        assert data["follower_units"] == ["radians", "native_motor_position"]
        params = parameter_dict_from_yaml_file(str(output), target_nodes=["stararm_calibration_mapping"])
        assert not params["hardware_validated"].value.bool_value
        parse_context = rclpy.context.Context()
        rclpy.init(args=["--ros-args", "--params-file", str(output)], context=parse_context)
        rclpy.shutdown(context=parse_context)
        assert node.count_publishers("/set_angle_topic") == 0
        time.sleep(0.6)
        plugin.update_feedback()
        assert plugin.table.item(0, 6).text() == "Unavailable"
        assert not plugin.save_button.isEnabled()
    finally:
        if plugin is not None:
            plugin.shutdown_plugin()
        node.destroy_node()
        rclpy.shutdown()


def test_plugin_opens_in_rqt(tmp_path, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    config = tmp_path / "rqt.yaml"
    config.write_text(yaml.safe_dump({
        "stararm_calibration_capture": {"ros__parameters": {
            "leader": {"id": "leader", "joint_states_topic": "/test_rqt/leader",
                       "arm_joints": ["joint1"]},
            "follower": {"id": "follower", "type": "stararm",
                         "joint_states_topic": "/test_rqt/follower",
                         "arm_joints": ["joint1"], "gripper_joint": "joint7_left"},
            "output_file": str(tmp_path / "map.yaml"),
        }},
        "stararm_calibration_gui": {"ros__parameters": settings()},
    }))
    rclpy.init(args=[])
    node = rclpy.create_node("rqt_discovery_test")
    publisher = node.create_publisher(JointState, "/test_rqt/leader", qos_profile_sensor_data)
    log_path = tmp_path / "rqt.log"
    with log_path.open("w") as log:
        process = subprocess.Popen(
            ["rqt", "--force-discover", "--standalone",
             "stararm_calibration.rqt_calibration.CalibrationPlugin",
             "--args", "--config", str(config)], stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline and publisher.get_subscription_count() == 0:
                assert process.poll() is None, log_path.read_text()
                rclpy.spin_once(node, timeout_sec=0.1)
            assert publisher.get_subscription_count() > 0, log_path.read_text()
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
