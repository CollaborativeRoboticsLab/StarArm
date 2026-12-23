from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    recorder = Node(
        package="stararm_lerobot",
        executable="recorder",
        output="screen",
        parameters=[LaunchConfiguration("config")],
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=PathJoinSubstitution([
                FindPackageShare("stararm_lerobot"), "config", "lerobot.yaml",
            ]),
            description="ROS parameters file for the recorder",
        ),
        recorder,
        RegisterEventHandler(OnProcessExit(
            target_action=recorder, on_exit=[Shutdown(reason="Recorder exited")])),
    ])
