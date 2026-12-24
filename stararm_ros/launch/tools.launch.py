from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "stararm102_description", package_name="stararm_moveit_config"
    ).to_moveit_configs()

    config_arg = DeclareLaunchArgument(
        "config",
        default_value=PathJoinSubstitution([
            FindPackageShare("stararm_ros"), "config", "leader_follower.yaml",
        ]),
    )
    load_config = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("stararm_ros"), "launch", "configure_leader_follower.launch.py",
        ])),
        launch_arguments={"config_section": "tools"}.items(),
    )
    enable_motion_arg = DeclareLaunchArgument(
        "enable_motion",
        default_value=LaunchConfiguration("yaml_enable_motion"),
        description="Allow enabled pose and gripper command functions to move the robot",
    )
    enable_pose_monitoring_arg = DeclareLaunchArgument(
        "enable_pose_monitoring",
        default_value=LaunchConfiguration("yaml_enable_pose_monitoring"),
    )
    enable_gripper_monitoring_arg = DeclareLaunchArgument(
        "enable_gripper_monitoring",
        default_value=LaunchConfiguration("yaml_enable_gripper_monitoring"),
    )
    enable_pose_commands_arg = DeclareLaunchArgument(
        "enable_pose_commands",
        default_value=LaunchConfiguration("yaml_enable_pose_commands"),
    )
    enable_gripper_commands_arg = DeclareLaunchArgument(
        "enable_gripper_commands",
        default_value=LaunchConfiguration("yaml_enable_gripper_commands"),
    )
    log_pose_arg = DeclareLaunchArgument(
        "log_pose",
        default_value=LaunchConfiguration("yaml_log_pose"),
        description="Log the current pose once per second",
    )

    tools_node = Node(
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
    )

    return LaunchDescription([
        config_arg,
        load_config,
        enable_motion_arg,
        enable_pose_monitoring_arg,
        enable_gripper_monitoring_arg,
        enable_pose_commands_arg,
        enable_gripper_commands_arg,
        log_pose_arg,
        tools_node,
    ])
