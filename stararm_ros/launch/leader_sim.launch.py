from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    urdf = PathJoinSubstitution([
        FindPackageShare("stararm_description"), "urdf", "star-arm-102.urdf",
    ])
    description = ParameterValue(Command(["cat ", urdf]), value_type=str)
    common = {"namespace": "stararm_sim/leader", "output": "screen"}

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
        launch_arguments={"config_section": "leader_sim"}.items(),
    )
    use_gui_arg = DeclareLaunchArgument(
        "use_gui",
        default_value=LaunchConfiguration("yaml_use_gui"),
        description="Use sliders for simulated leader joints",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value=LaunchConfiguration("yaml_use_rviz"),
        description="Start a separate RViz window for the leader model",
    )
    hardware_teleop_arg = DeclareLaunchArgument(
        "use_hardware_teleop",
        default_value=LaunchConfiguration("yaml_use_hardware_teleop"),
        description="Use physical leader feedback instead of simulated joints",
    )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": description}],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        **common,
    )
    joint_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration("use_gui"), "'.lower() in ('true', '1') and '",
            LaunchConfiguration("use_hardware_teleop"), "'.lower() in ('false', '0')",
        ])),
        **common,
    )
    joint_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration("use_gui"), "'.lower() in ('false', '0') and '",
            LaunchConfiguration("use_hardware_teleop"), "'.lower() in ('false', '0')",
        ])),
        **common,
    )
    hardware_relay = Node(
        package="stararm_tools",
        executable="leader_joint_state_relay.py",
        remappings=[("hardware_joint_states", "/stararm/leader/joint_states")],
        condition=IfCondition(LaunchConfiguration("use_hardware_teleop")),
        **common,
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", PathJoinSubstitution([
            FindPackageShare("stararm_ros"), "config", "follower.rviz",
        ])],
        remappings=[
            ("/robot_description", "/stararm_sim/leader/robot_description"),
            ("/tf", "/stararm_sim/leader/tf"),
            ("/tf_static", "/stararm_sim/leader/tf_static"),
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        **common,
    )

    return LaunchDescription([
        config_arg,
        load_config,
        use_gui_arg,
        use_rviz_arg,
        hardware_teleop_arg,
        state_publisher,
        joint_gui,
        joint_publisher,
        hardware_relay,
        rviz,
    ])
