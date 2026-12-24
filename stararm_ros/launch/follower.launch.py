from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def unavailable(context):
    raise RuntimeError(
        "Physical Star Arm follower control is not implemented: calibrated mapping, "
        "streaming control and stop behavior are required")


def generate_launch_description():
    enabled = LaunchConfiguration("enable_hardware")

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
        launch_arguments={"config_section": "follower"}.items(),
    )
    enable_hardware_arg = DeclareLaunchArgument(
        "enable_hardware",
        default_value=LaunchConfiguration("yaml_enable_hardware"),
        description="Physical follower control is not yet available",
    )
    disabled_message = LogInfo(
        msg="Physical follower disabled; hardware control is not implemented",
        condition=UnlessCondition(enabled),
    )
    reject_hardware = OpaqueFunction(function=unavailable, condition=IfCondition(enabled))

    return LaunchDescription([
        config_arg,
        load_config,
        enable_hardware_arg,
        disabled_message,
        reject_hardware,
    ])
