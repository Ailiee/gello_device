import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def load_yaml(file_path):
    if not os.path.exists(file_path):
        raise FileNotFoundError(f"File not found: {file_path}")
    with open(file_path, "r") as file:
        return yaml.safe_load(file)


def generate_robot_nodes(context):
    config_file_name = LaunchConfiguration("config_file").perform(context)
    package_config_dir = FindPackageShare("gello_device").perform(context)
    config_file = os.path.join(package_config_dir, "config", config_file_name)
    configs = load_yaml(config_file)
    nodes = []
    for _, config in configs.items():
        namespace = config.get("namespace", "")
        parameters = [{key: value} for key, value in config.items() if key != "namespace"]
        nodes.append(
            Node(
                package="gello_device",
                executable="gello_node",
                name="gello_node",
                namespace=namespace,
                output="screen",
                parameters=parameters,
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="gello_config.yaml",
                description="Name of the gello configuration file to load",
            ),
            OpaqueFunction(function=generate_robot_nodes),
        ]
    )