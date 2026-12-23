from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("rebotarm_bringup")
    urdf = PathJoinSubstitution([share, "description", "RS", "urdf", "ReBot_Arm_RS.urdf"])
    compat = PathJoinSubstitution([share, "launch", "rviz_urdf_compat.py"])
    description = ParameterValue(Command(["python3 ", compat, " ", urdf]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("visualize", default_value="true",
                              description="Publish the virtual B601-RS robot description and TF"),
        DeclareLaunchArgument("use_rviz", default_value="true",
                              description="Start RViz for the virtual follower"),
        Node(
            package="stararm_tools", executable="leader_follower_preview.py",
            namespace="stararm_sim/follower", output="screen",
            remappings=[("leader_joint_states", "/stararm_sim/leader/joint_states")],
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
            arguments=["-d", PathJoinSubstitution([share, "rviz", "rebotarm.rviz"])],
            remappings=[
                ("/robot_description", "/stararm_sim/follower/robot_description"),
                ("/tf", "/stararm_sim/follower/tf"),
                ("/tf_static", "/stararm_sim/follower/tf_static"),
            ],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ])
