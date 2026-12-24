"""Read-only live comparison of leader and follower feedback."""

import argparse
import math
import threading
from collections.abc import Sequence
from datetime import datetime, timezone

from ament_index_python.packages import get_package_share_directory
from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtWidgets import (
    QCheckBox, QHeaderView, QLabel, QPushButton, QSlider, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter, parameter_dict_from_yaml_file
from rqt_gui_py.plugin import Plugin

from .capture import CalibrationCapture, write_mapping


def load_parameters(path, section):
    messages = parameter_dict_from_yaml_file(path, target_nodes=[section])
    return {name: Parameter.from_parameter_msg(message).value for name, message in messages.items()}


def validate_gui_settings(settings, count):
    expected = {"scales", "offsets", "arm_tolerance_deg", "gripper_tolerance",
                "slider_range_deg", "gripper_slider_range"}
    if set(settings) != expected:
        raise ValueError(f"GUI parameters must contain exactly: {', '.join(sorted(expected))}")
    for key in ("scales", "offsets"):
        values = settings[key]
        if (not isinstance(values, Sequence) or isinstance(values, str) or len(values) != count
                or any(not isinstance(value, (int, float)) or not math.isfinite(value)
                       for value in values)):
            raise ValueError(f"{key} must contain {count} finite numeric values")
    if any(value == 0 for value in settings["scales"]):
        raise ValueError("Scales must be nonzero")
    for key in ("arm_tolerance_deg", "gripper_tolerance", "slider_range_deg", "gripper_slider_range"):
        value = settings[key]
        if not isinstance(value, (float, int)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be positive and finite")


def apply_mapping(settings, mapping, capture_settings):
    expected = {"source", "source_url", "hardware_validated", "follower_type",
                "leader_joints", "follower_joints", "leader_units", "follower_units",
                "scales", "offsets"}
    if set(mapping) != expected:
        raise ValueError(f"Mapping parameters must contain exactly: {', '.join(sorted(expected))}")
    if (mapping["hardware_validated"] is not False
            or mapping["follower_type"] != "rebotarm"
            or capture_settings["follower.type"] != "rebotarm"
            or mapping["leader_units"] != "radians"
            or mapping["follower_units"] != "motor radians"):
        raise ValueError("Mapping requires unvalidated reBot motor-radian feedback")
    leader = [*capture_settings["leader.arm_joints"], capture_settings["leader.gripper_joint"]]
    follower = [*capture_settings["follower.arm_joints"], capture_settings["follower.gripper_joint"]]
    if mapping["leader_joints"] != leader or mapping["follower_joints"] != follower:
        raise ValueError("Mapping joint order does not match capture configuration")
    result = {**settings, "scales": mapping["scales"], "offsets": mapping["offsets"]}
    validate_gui_settings(result, len(leader))
    return result


def compare_observations(observations, settings, rebot):
    rows = []
    for index, observation in enumerate(observations):
        gripper = index == len(observations) - 1
        leader_mapped = settings["scales"][index] * observation.leader + settings["offsets"][index]
        delta = leader_mapped - observation.follower
        if not math.isfinite(leader_mapped) or not math.isfinite(delta):
            raise ValueError("Comparison result is not finite")
        angular = not gripper or not rebot
        multiplier = 180.0 / math.pi if angular else 1.0
        tolerance = settings["arm_tolerance_deg"] if angular else settings["gripper_tolerance"]
        span = settings["slider_range_deg"] if angular else settings["gripper_slider_range"]
        shown_delta = delta * multiplier
        if not math.isfinite(shown_delta) or not math.isfinite(observation.leader * 180.0 / math.pi):
            raise ValueError("Comparison in display units is not finite")
        rows.append({
            "leader": observation.leader * 180.0 / math.pi,
            "mapped": leader_mapped * multiplier,
            "follower": observation.follower * multiplier,
            "delta": shown_delta,
            "unit": "deg" if angular else "motor units",
            "matched": abs(shown_delta) <= tolerance,
            "slider": round(1000 * max(-1.0, min(1.0, shown_delta / span))),
        })
    return rows


class CalibrationPlugin(Plugin):
    def __init__(self, context):
        super().__init__(context)
        self.setObjectName("StarArmCalibration")
        parser = argparse.ArgumentParser(add_help=False)
        parser.add_argument("--config", default=(
            get_package_share_directory("stararm_calibration") + "/config/capture.yaml"))
        parser.add_argument("--mapping", help="Optional ROS parameter YAML preview mapping")
        args, unknown = parser.parse_known_args(context.argv())
        if unknown:
            raise ValueError(f"Unknown calibration plugin arguments: {unknown}")
        values = load_parameters(args.config, "stararm_calibration_capture")
        self.node = CalibrationCapture(
            parameter_overrides=[Parameter(name, value=value) for name, value in values.items()])
        self.executor = None
        self.thread = None
        try:
            self.settings = load_parameters(args.config, "stararm_calibration_gui")
            if args.mapping:
                mapping = load_parameters(args.mapping, "stararm_calibration_mapping")
                self.settings = apply_mapping(self.settings, mapping, self.node.settings)
            self.leader_joints = [
                *self.node.settings["leader.arm_joints"], self.node.settings["leader.gripper_joint"]]
            self.follower_joints = [
                *self.node.settings["follower.arm_joints"], self.node.settings["follower.gripper_joint"]]
            validate_gui_settings(self.settings, len(self.leader_joints))
            self.rebot = self.node.settings["follower.type"] == "rebotarm"
            self.saved = False
            self._create_widget(context)
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            self.thread = threading.Thread(target=self.executor.spin)
            self.thread.start()
            self.timer = QTimer(self.widget)
            self.timer.timeout.connect(self.update_feedback)
            self.timer.start(50)
        except Exception:
            if self.executor is not None:
                self.executor.shutdown()
            if self.thread is not None:
                self.thread.join()
            self.node.destroy_node()
            raise

    def _create_widget(self, context):
        self.widget = QWidget()
        self.widget.setWindowTitle("StarArm alignment (read only)")
        layout = QVBoxLayout(self.widget)
        warning = QLabel(
            "READ ONLY — Preview mapping is unverified. Move the leader manually; "
            "matching numbers do not prove physical alignment or safe motion.")
        warning.setWordWrap(True)
        layout.addWidget(warning)
        self.table = QTableWidget(len(self.leader_joints), 7)
        self.table.setHorizontalHeaderLabels([
            "Leader → follower", "Leader (deg)", "Mapped leader", "Follower", "Delta",
            "−     0     +", "Status"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.sliders = []
        for index, (leader, follower) in enumerate(zip(self.leader_joints, self.follower_joints)):
            self.table.setItem(index, 0, QTableWidgetItem(f"{leader} → {follower}"))
            for column in range(1, 5):
                self.table.setItem(index, column, QTableWidgetItem("—"))
            slider = QSlider(Qt.Horizontal)
            slider.setRange(-1000, 1000)
            slider.setValue(0)
            slider.setEnabled(False)
            slider.setTickPosition(QSlider.TicksBelow)
            slider.setTickInterval(1000)
            span = (self.settings["gripper_slider_range"] if self.rebot
                    and index == len(self.leader_joints) - 1 else self.settings["slider_range_deg"])
            unit = "motor units" if self.rebot and index == len(self.leader_joints) - 1 else "degrees"
            slider.setToolTip(f"Delta, clipped to ±{span:g} {unit}; exact value is shown separately")
            self.table.setCellWidget(index, 5, slider)
            self.table.setItem(index, 6, QTableWidgetItem("No feedback"))
            self.sliders.append(slider)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        layout.addWidget(self.table)
        self.status = QLabel("Waiting for fresh feedback.")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.message = QLabel("")
        self.message.setWordWrap(True)
        layout.addWidget(self.message)
        self.confirmation = QCheckBox(
            "I physically checked the reference pose, joint directions and gripper conversion.")
        layout.addWidget(self.confirmation)
        self.save_button = QPushButton("Save unvalidated alignment")
        self.save_button.setEnabled(False)
        self.save_button.clicked.connect(self.save)
        layout.addWidget(self.save_button)
        self.widget.resize(1050, 450)
        context.add_widget(self.widget)

    def observations(self):
        return [
            self.node.snapshot(leader, follower, self.rebot and index == len(self.leader_joints) - 1, 0.0)
            for index, (leader, follower) in enumerate(zip(self.leader_joints, self.follower_joints))
        ]

    def update_feedback(self):
        matching = 0
        errors = []
        for index, (leader, follower) in enumerate(zip(self.leader_joints, self.follower_joints)):
            try:
                observation = self.node.snapshot(
                    leader, follower, self.rebot and index == len(self.leader_joints) - 1, 0.0)
                single_settings = {
                    **self.settings,
                    "scales": [self.settings["scales"][index]],
                    "offsets": [self.settings["offsets"][index]],
                }
                raw_gripper = self.rebot and index == len(self.leader_joints) - 1
                row = compare_observations([observation], single_settings, raw_gripper)[0]
            except ValueError as exc:
                errors.append(f"{leader}: {exc}")
                self.sliders[index].setValue(0)
                for column in range(1, 5):
                    self.table.item(index, column).setText("—")
                self.table.item(index, 6).setText("Unavailable")
                continue
            for column, text in enumerate((
                    f"{row['leader']:.2f}", f"{row['mapped']:.2f} {row['unit']}",
                    f"{row['follower']:.2f} {row['unit']}",
                    f"{row['delta']:+.2f} {row['unit']}"), start=1):
                self.table.item(index, column).setText(text)
            self.sliders[index].setValue(row["slider"])
            self.table.item(index, 6).setText("Within tolerance" if row["matched"] else "Adjust")
            matching += int(row["matched"])
        if errors:
            self.status.setText(f"Feedback unavailable: {'; '.join(errors)}")
        else:
            self.status.setText(
                f"{matching}/{len(self.leader_joints)} joints within tolerance — "
                "unverified preview; no hardware is commanded.")
        self.save_button.setEnabled(
            not self.saved and not errors and matching == len(self.leader_joints)
            and self.confirmation.isChecked())

    def save(self):
        try:
            observations = self.observations()
            rows = compare_observations(observations, self.settings, self.rebot)
            if not self.confirmation.isChecked() or not all(row["matched"] for row in rows):
                raise ValueError("Confirm the physical reference and align every joint before saving")
            s = self.node.settings
            scales = list(self.settings["scales"])
            parameters = {
                "schema_version": 1,
                "mapping_model": "follower = scale * leader + offset",
                "capture_method": "manual_aligned_reference",
                "hardware_validated": False,
                "captured_at_utc": datetime.now(timezone.utc).isoformat(),
                "leader_id": s["leader.id"],
                "follower_id": s["follower.id"],
                "follower_type": s["follower.type"],
                "leader_topic": s["leader.joint_states_topic"],
                "follower_topic": s["follower.joint_states_topic"],
                "gripper_topic": (s["follower.gripper_topic"] if self.rebot
                                  else s["follower.joint_states_topic"]),
                "leader_joints": self.leader_joints,
                "follower_joints": self.follower_joints,
                "leader_units": ["radians"] * len(rows),
                "follower_units": ["radians"] * (len(rows) - 1)
                                  + ["native_motor_position" if self.rebot else "radians"],
                "follower_sources": ["joint_state"] * (len(rows) - 1)
                                    + ["gripper_motor_state" if self.rebot else "joint_state"],
                "leader_reference": [o.leader for o in observations],
                "follower_reference": [o.follower for o in observations],
                "leader_stamp_ns": [o.leader_stamp_ns for o in observations],
                "follower_stamp_ns": [o.follower_stamp_ns for o in observations],
                "follower_status": [o.follower_status for o in observations],
                "scales": scales,
                "comparison_offsets": list(self.settings["offsets"]),
                "offsets": [o.follower - scale * o.leader for o, scale in zip(observations, scales)],
                "arm_tolerance_deg": self.settings["arm_tolerance_deg"],
                "gripper_tolerance": self.settings["gripper_tolerance"],
            }
            write_mapping(s["output_file"], parameters)
            self.saved = True
            self.message.setText(f"Saved unvalidated mapping: {s['output_file']}")
            self.save_button.setEnabled(False)
        except (ValueError, OSError) as exc:
            self.message.setText(f"Not saved: {exc}")
            self.save_button.setEnabled(False)

    def shutdown_plugin(self):
        self.timer.stop()
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()
