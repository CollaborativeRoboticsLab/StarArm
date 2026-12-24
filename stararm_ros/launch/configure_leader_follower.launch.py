from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration
from rclpy.parameter import Parameter, parameter_dict_from_yaml_file


def load_defaults(context):
    path = LaunchConfiguration("config").perform(context)
    section = LaunchConfiguration("config_section").perform(context)
    schemas = {
        "leader": {"enable_hardware": bool, "port": str},
        "leader_sim": {"use_gui": bool, "use_rviz": bool, "use_hardware_teleop": bool},
        "follower": {"enable_hardware": bool},
        "follower_sim": {"visualize": bool, "use_rviz": bool, "leader_topic": str},
        "tools": {
            "enable_motion": bool,
            "enable_pose_monitoring": bool,
            "enable_gripper_monitoring": bool,
            "enable_pose_commands": bool,
            "enable_gripper_commands": bool,
            "log_pose": bool,
        },
    }
    parameters = parameter_dict_from_yaml_file(path, target_nodes=[section])
    values = {name: Parameter.from_parameter_msg(value).value for name, value in parameters.items()}
    expected = schemas[section]
    if not isinstance(values, dict) or set(values) != set(expected):
        raise ValueError(f"{path}: section {section} must contain {list(expected)}")
    for key, value_type in expected.items():
        if not isinstance(values[key], value_type):
            raise ValueError(f"{path}: {section}.{key} must be {value_type.__name__}")
    return [
        SetLaunchConfiguration(
            f"yaml_{key}", str(value).lower() if isinstance(value, bool) else value
        )
        for key, value in values.items()
    ]


def generate_launch_description():
    load_configuration = OpaqueFunction(function=load_defaults)

    return LaunchDescription([
        load_configuration,
    ])
