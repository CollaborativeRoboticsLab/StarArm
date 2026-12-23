from launch import LaunchDescription
from launch_ros.actions import Node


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
                package="stararm_driver",
                executable="stararm102_controller",
                name="stararm102_controller",
                output="screen",
            )
        ]
    )
