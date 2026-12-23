from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "stararm102_description", package_name="stararm_moveit_config"
    ).to_moveit_configs()

    return LaunchDescription([
        DeclareLaunchArgument(
            "enable_motion", default_value="false",
            description="Allow enabled pose and gripper command functions to move the robot"),
        DeclareLaunchArgument("enable_pose_monitoring", default_value="true"),
        DeclareLaunchArgument("enable_gripper_monitoring", default_value="true"),
        DeclareLaunchArgument("enable_pose_commands", default_value="true"),
        DeclareLaunchArgument("enable_gripper_commands", default_value="true"),
        DeclareLaunchArgument(
            "log_pose", default_value="false",
            description="Log the current pose once per second"),
        Node(
            package="stararm_tools",
            executable="stararm_tools_node",
            name="stararm_tools",
            output="screen",
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                moveit_config.planning_pipelines,
                moveit_config.joint_limits,
                {
                    "enable_motion": ParameterValue(
                        LaunchConfiguration("enable_motion"), value_type=bool),
                    "enable_pose_monitoring": ParameterValue(
                        LaunchConfiguration("enable_pose_monitoring"), value_type=bool),
                    "enable_gripper_monitoring": ParameterValue(
                        LaunchConfiguration("enable_gripper_monitoring"), value_type=bool),
                    "enable_pose_commands": ParameterValue(
                        LaunchConfiguration("enable_pose_commands"), value_type=bool),
                    "enable_gripper_commands": ParameterValue(
                        LaunchConfiguration("enable_gripper_commands"), value_type=bool),
                    "log_pose": ParameterValue(
                        LaunchConfiguration("log_pose"), value_type=bool),
                },
            ],
        ),
    ])
