from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = str(Path(get_package_share_directory("mid360_lidar"))/"config/mid360.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default),
        Node(package="mid360_lidar", executable="mid360_node", name="mid360_driver",
             output="screen", parameters=[LaunchConfiguration("params_file")]),
    ])
