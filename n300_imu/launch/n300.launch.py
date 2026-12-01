from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = str(Path(get_package_share_directory("n300_imu")) / "config/n300.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=config),
        Node(package="n300_imu", executable="n300_node", name="n300_driver",
             output="screen", parameters=[LaunchConfiguration("params_file")]),
    ])
