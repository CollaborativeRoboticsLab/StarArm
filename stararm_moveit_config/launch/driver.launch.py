from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Create and return the launch description
    return LaunchDescription(
        [
            Node(
                package="stararm_driver",
                executable="driver",
                name="stararm102_driver",
                output="screen",
            ),
            Node(
                package="stararm_controller",
                executable="stararm102_controller",
                name="stararm102_controller",
                output="screen",
            )
        ]
    )
