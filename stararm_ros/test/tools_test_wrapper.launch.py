from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace"),
        DeclareLaunchArgument("file"),
        DeclareLaunchArgument("package", default_value="stararm_ros"),
        DeclareLaunchArgument("log_pose", default_value="false"),
        GroupAction([
            PushRosNamespace(LaunchConfiguration("namespace")),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare(LaunchConfiguration("package")),
                    "launch", LaunchConfiguration("file"),
                ])),
            ),
        ]),
    ])
