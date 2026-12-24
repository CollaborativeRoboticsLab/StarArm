import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import rclpy
from geometry_msgs.msg import Pose
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
from sensor_msgs.msg import JointState
from stararm_msgs.msg import GripperCommand, SetAngle


def test_tools_options(tmp_path, monkeypatch):
    namespace = "/tools_test_" + uuid.uuid4().hex
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 100))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    wrapper = Path(__file__).with_name("tools_test_wrapper.launch.py")
    config = tmp_path / "tools.yaml"
    config.write_text(
        "tools:\n  ros__parameters:\n"
        "    enable_motion: false\n"
        "    enable_pose_monitoring: true\n"
        "    enable_gripper_monitoring: false\n"
        "    enable_pose_commands: true\n"
        "    enable_gripper_commands: true\n"
        "    log_pose: false\n"
    )
    processes = []
    logs = []
    rclpy.init()
    node = rclpy.create_node("tools_test")

    def start(name, filename, *args):
        log_path = tmp_path / (name + ".log")
        log = log_path.open("w+")
        logs.append(log)
        process = subprocess.Popen(
            ["ros2", "launch", str(wrapper), "namespace:=" + namespace,
             "file:=" + filename, *args],
            stdout=log, stderr=subprocess.STDOUT,
        )
        processes.append(process)
        return process, log_path

    def stop(process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=5)

    def wait_for(predicate, seconds=60):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(node, timeout_sec=0.1)
        contents = "\n".join(Path(log.name).read_text() for log in logs)
        raise AssertionError("Timed out waiting for ROS state:\n" + contents)

    poses, commands = [], []
    pose_sub = node.create_subscription(
        Pose, namespace + "/real_position_orientation", poses.append, 10)
    command_sub = node.create_subscription(
        SetAngle, namespace + "/set_angle_topic", commands.append, 10)
    gripper_pub = node.create_publisher(
        GripperCommand, namespace + "/gripper_command_topic", 10)
    goal_pub = node.create_publisher(Pose, namespace + "/position_orientation_topic", 10)
    joint_pub = node.create_publisher(JointState, namespace + "/joint_states", 10)

    def publish_joints():
        msg = JointState()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.name = [f"joint{i}" for i in range(1, 7)] + ["joint7_left"]
        msg.position = [0.0] * len(msg.name)
        joint_pub.publish(msg)

    try:
        _, moveit_log = start("moveit", "move_group.launch.py", "package:=stararm_moveit_config")
        monitor, monitor_log = start(
            "monitor", "tools.launch.py", f"config:={config}", "log_pose:=true")
        wait_for(lambda: node.count_publishers(namespace + "/real_position_orientation") > 0)
        wait_for(lambda: "Listening to joint states" in monitor_log.read_text())
        assert node.count_publishers(namespace + "/real_gripper_command") == 0
        for _ in range(25):
            rclpy.spin_once(node, timeout_sec=0.1)
        assert not poses

        joint_timer = node.create_timer(0.1, publish_joints)
        wait_for(lambda: bool(poses))
        pose = poses[-1]
        assert math.sqrt(pose.position.x ** 2 + pose.position.y ** 2 + pose.position.z ** 2) > 0.01
        assert gripper_pub.get_subscription_count() == 0
        assert goal_pub.get_subscription_count() == 0
        assert node.count_publishers(namespace + "/set_angle_topic") == 0
        gripper_pub.publish(GripperCommand(command="open"))
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        assert not commands

        client = node.create_client(
            SetParametersAtomically, namespace + "/stararm_tools/set_parameters_atomically")
        assert client.wait_for_service(timeout_sec=5)
        request = SetParametersAtomically.Request()
        request.parameters = [Parameter(
            name="enable_motion",
            value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True))]
        result = client.call_async(request)
        rclpy.spin_until_future_complete(node, result, timeout_sec=5)
        assert result.done() and not result.result().result.successful
        stop(monitor)
        wait_for(lambda: node.count_publishers(namespace + "/real_position_orientation") == 0)

        enabled, _ = start(
            "enabled", "tools.launch.py", f"config:={config}",
            "enable_motion:=true", "enable_gripper_monitoring:=true")
        wait_for(lambda: gripper_pub.get_subscription_count() == 1)
        wait_for(lambda: node.count_publishers(namespace + "/set_angle_topic") == 1)
        wait_for(lambda: node.count_publishers(namespace + "/real_gripper_command") == 1)
        gripper_pub.publish(GripperCommand(command="invalid"))
        for _ in range(15):
            rclpy.spin_once(node, timeout_sec=0.1)
        assert not commands
        gripper_pub.publish(GripperCommand(command="open"))
        wait_for(lambda: len(commands) == 1)
        assert list(commands[0].servo_id) == [6]
        assert list(commands[0].target_angle) == [90.0]
        assert list(commands[0].time) == [1000]
        wait_for(lambda: goal_pub.get_subscription_count() == 1)
        goal_pub.publish(poses[-1])
        wait_for(lambda: "Received request" in moveit_log.read_text(), 30)
        stop(enabled)
        wait_for(lambda: node.count_publishers(namespace + "/real_position_orientation") == 0)
        wait_for(lambda: gripper_pub.get_subscription_count() == 0)

        pose_disabled, _ = start(
            "pose_disabled", "tools.launch.py", "enable_motion:=true",
            "enable_pose_monitoring:=false",
            "enable_gripper_commands:=false")
        wait_for(lambda: goal_pub.get_subscription_count() == 1)
        wait_for(lambda: node.count_publishers(namespace + "/real_gripper_command") == 1)
        assert node.count_publishers(namespace + "/real_position_orientation") == 0
        assert gripper_pub.get_subscription_count() == 0
        assert node.count_publishers(namespace + "/set_angle_topic") == 0
        stop(pose_disabled)
        wait_for(lambda: goal_pub.get_subscription_count() == 0)
        wait_for(lambda: node.count_publishers(namespace + "/real_gripper_command") == 0)

        start("gripper_disabled", "tools.launch.py", "enable_motion:=true",
              "enable_gripper_monitoring:=false", "enable_pose_commands:=false")
        wait_for(lambda: node.count_publishers(namespace + "/real_position_orientation") == 1)
        wait_for(lambda: gripper_pub.get_subscription_count() == 1)
        assert node.count_publishers(namespace + "/real_gripper_command") == 0
        assert goal_pub.get_subscription_count() == 0
    finally:
        for process in reversed(processes):
            stop(process)
        node.destroy_node()
        rclpy.shutdown()
        for log in logs:
            log.close()
