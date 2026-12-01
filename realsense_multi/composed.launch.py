"""One hardware-owner process per camera, with a subscription-only preview component."""
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode,ParameterValue


def launch_camera(context):
    from realsense_multi.config import valid_alias
    alias=valid_alias(LaunchConfiguration('camera').perform(context))
    params=yaml.safe_load(Path(LaunchConfiguration('runtime').perform(context)).read_text())
    # Numeric serial strings and comma-separated profiles must remain strings.
    params={k:ParameterValue(v,value_type=str) if isinstance(v,str) else v for k,v in params.items()}
    return [ComposableNodeContainer(name=alias+'_container',namespace='/camera',
        package='rclcpp_components',executable='component_container',output='screen',
        composable_node_descriptions=[
            ComposableNode(package='realsense2_camera',plugin='realsense2_camera::RealSenseNodeFactory',
                name=alias,namespace='/camera',parameters=[params],extra_arguments=[{'use_intra_process_comms':True}]),
            ComposableNode(package='s600_preview_native',plugin='s600_preview::PreviewComponent',
                name=alias+'_preview',namespace='/camera',parameters=[{'camera_alias':alias}],
                extra_arguments=[{'use_intra_process_comms':True}])])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('camera'),DeclareLaunchArgument('runtime'),
        OpaqueFunction(function=launch_camera)])
