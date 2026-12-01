from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_fusion(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    overrides = {name: value(name)
                 for name in ('mode', 'output_topic', 'pointcloud2_topic') if value(name)}
    publish_pointcloud2 = value('publish_pointcloud2')
    if publish_pointcloud2:
        overrides['publish_pointcloud2'] = publish_pointcloud2 == 'true'
    return [Node(
        package='dual_lidar_fusion',
        executable='dual_lidar_fusion_node',
        name='dual_lidar_fusion',
        namespace=value('namespace'),
        parameters=[value('params_file'), overrides],
        output='screen',
    )]


def generate_launch_description():
    share = Path(get_package_share_directory('dual_lidar_fusion'))
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'fusion.yaml')),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('mode', default_value='', choices=['', 'single', 'dual', 'auto']),
        DeclareLaunchArgument('output_topic', default_value=''),
        DeclareLaunchArgument('pointcloud2_topic', default_value=''),
        DeclareLaunchArgument('publish_pointcloud2', default_value='', choices=['', 'true', 'false']),
        OpaqueFunction(function=launch_fusion),
    ])
