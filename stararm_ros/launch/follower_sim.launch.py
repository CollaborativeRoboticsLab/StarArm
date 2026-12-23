from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    urdf = PathJoinSubstitution([
        FindPackageShare("stararm_description"), "urdf", "star-arm-102.urdf"])
    description = ParameterValue(Command(["cat ", urdf]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=PathJoinSubstitution([
            FindPackageShare("stararm_ros"), "config", "leader_follower.yaml"])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("stararm_ros"), "launch", "configure_leader_follower.launch.py"])),
            launch_arguments={"config_section": "follower_sim"}.items()),
        DeclareLaunchArgument("visualize", default_value=LaunchConfiguration("yaml_visualize"),
                              description="Publish the virtual Star Arm FL description and TF"),
        DeclareLaunchArgument("use_rviz", default_value=LaunchConfiguration("yaml_use_rviz"),
                              description="Start RViz for the virtual follower"),
        DeclareLaunchArgument("leader_topic", default_value=LaunchConfiguration("yaml_leader_topic"),
                              description="Leader feedback topic; select physical or simulated input"),
        Node(
            package="stararm_tools", executable="leader_follower_preview.py",
            namespace="stararm_sim/follower", output="screen",
            remappings=[("leader_joint_states", LaunchConfiguration("leader_topic"))],
        ),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            namespace="stararm_sim/follower", output="screen",
            parameters=[{"robot_description": description}],
            remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
            condition=IfCondition(LaunchConfiguration("visualize")),
        ),
        Node(
            package="rviz2", executable="rviz2", output="screen",
            arguments=["-d", PathJoinSubstitution([
                FindPackageShare("stararm_ros"), "config", "follower.rviz"])],
            remappings=[
                ("/robot_description", "/stararm_sim/follower/robot_description"),
                ("/tf", "/stararm_sim/follower/tf"),
                ("/tf_static", "/stararm_sim/follower/tf_static"),
            ],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ])
