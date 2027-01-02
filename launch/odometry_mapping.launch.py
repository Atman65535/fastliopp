import os
from launch import LaunchDescription
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription

def generate_launch_description():
    pkg_path = FindPackageShare("fastliopp").find("fastliopp")
    config_path = os.path.join(pkg_path, "config/odometry_cfg.yaml")
    odometry_node = Node(
        package="fastliopp",
        executable="fastliopp",
        parameters=[
            config_path
        ]
    )

    desc = LaunchDescription()
    desc.add_action(odometry_node)

    return desc
