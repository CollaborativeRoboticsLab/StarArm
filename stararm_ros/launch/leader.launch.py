from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def check_port(context):
    if not LaunchConfiguration("port").perform(context).strip():
        raise RuntimeError("Set port:=<leader serial device> when enabling hardware")
    return []


def generate_launch_description():
    enabled = LaunchConfiguration("enable_hardware")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=PathJoinSubstitution([
            FindPackageShare("stararm_ros"), "config", "leader_follower.yaml"])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("stararm_ros"), "launch", "configure_leader_follower.launch.py"])),
            launch_arguments={"config_section": "leader"}.items()),
        DeclareLaunchArgument("enable_hardware", default_value=LaunchConfiguration("yaml_enable_hardware"),
                              description="Connect to the physical leader for read-only feedback"),
        DeclareLaunchArgument("port", default_value=LaunchConfiguration("yaml_port"),
                              description="Leader serial device"),
        LogInfo(msg="Physical leader disabled; set enable_hardware:=true and port:=<device>",
                condition=UnlessCondition(enabled)),
        OpaqueFunction(function=check_port, condition=IfCondition(enabled)),
        Node(package="stararm_driver", executable="leader_reader",
             namespace="stararm/leader", output="screen",
             parameters=[{"port": LaunchConfiguration("port")}],
             condition=IfCondition(enabled)),
    ])
