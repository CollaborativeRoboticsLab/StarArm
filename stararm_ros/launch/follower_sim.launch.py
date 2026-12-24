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
        FindPackageShare("stararm_description"), "urdf", "star-arm-102.urdf",
    ])
    description = ParameterValue(Command(["cat ", urdf]), value_type=str)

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
        launch_arguments={"config_section": "follower_sim"}.items(),
    )
    visualize_arg = DeclareLaunchArgument(
        "visualize",
        default_value=LaunchConfiguration("yaml_visualize"),
        description="Publish the virtual Star Arm FL description and TF",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value=LaunchConfiguration("yaml_use_rviz"),
        description="Start RViz for the virtual follower",
    )
    leader_topic_arg = DeclareLaunchArgument(
        "leader_topic",
        default_value=LaunchConfiguration("yaml_leader_topic"),
        description="Leader feedback topic; select physical or simulated input",
    )

    follower_preview = Node(
        package="stararm_tools",
        executable="leader_follower_preview.py",
        namespace="stararm_sim/follower",
        output="screen",
        remappings=[("leader_joint_states", LaunchConfiguration("leader_topic"))],
    )
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="stararm_sim/follower",
        output="screen",
        parameters=[{"robot_description": description}],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        condition=IfCondition(LaunchConfiguration("visualize")),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", PathJoinSubstitution([
            FindPackageShare("stararm_ros"), "config", "follower.rviz",
        ])],
        remappings=[
            ("/robot_description", "/stararm_sim/follower/robot_description"),
            ("/tf", "/stararm_sim/follower/tf"),
            ("/tf_static", "/stararm_sim/follower/tf_static"),
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription([
        config_arg,
        load_config,
        visualize_arg,
        use_rviz_arg,
        leader_topic_arg,
        follower_preview,
        state_publisher,
        rviz,
    ])
