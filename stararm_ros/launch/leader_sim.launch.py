from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    urdf = PathJoinSubstitution([
        FindPackageShare("stararm_description"), "urdf", "star-arm-102.urdf"])
    description = ParameterValue(Command(["cat ", urdf]), value_type=str)
    common = {"namespace": "stararm_sim/leader", "output": "screen"}
    return LaunchDescription([
        DeclareLaunchArgument("use_gui", default_value="true",
                              description="Use sliders for simulated leader joints"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}],
             remappings=[("/tf", "tf"), ("/tf_static", "tf_static")], **common),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(LaunchConfiguration("use_gui")), **common),
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             condition=UnlessCondition(LaunchConfiguration("use_gui")), **common),
    ])
