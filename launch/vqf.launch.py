import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("vqf"), "config", "vqf.yaml")
    return LaunchDescription(
        [
            Node(
                package="vqf",
                executable="vqf_node",
                name="vqf",
                parameters=[config],
                remappings=[
                    ("imu/data_raw", "imu/data_raw"),
                    ("imu/mag", "imu/mag"),
                    ("imu/data", "imu/data"),
                ],
                output="screen",
            ),
        ]
    )
