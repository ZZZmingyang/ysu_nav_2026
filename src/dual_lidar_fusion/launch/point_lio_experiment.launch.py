from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_experiment(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('dual_lidar_fusion'))
    point_lio_file = value('point_lio_params_file')
    gravity_file = value('point_lio_gravity_params_file')
    imu_topic = value('imu_topic')
    namespace = value('namespace')
    if not point_lio_file:
        if imu_topic.strip('/') != 'livox/imu':
            raise ValueError('Select a calibrated point_lio_params_file when replacing the main MID360 IMU')
        gravity_file = gravity_file or str(share / 'config' / 'point_lio_mid360_gravity.yaml')
        bringup = Path(get_package_share_directory('pb2025_nav_bringup'))
        point_lio_file = str(bringup / 'config' / 'reality' / 'nav2_params.yaml')
        if namespace.strip('/'):
            from nav2_common.launch import RewrittenYaml
            point_lio_file = RewrittenYaml(
                source_file=point_lio_file, root_key=namespace.strip('/'), param_rewrites={})

    fusion = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / 'fusion.launch.py')),
        launch_arguments={
            'params_file': value('fusion_params_file') or str(share / 'config' / 'fusion.yaml'),
            'namespace': namespace,
            'mode': value('mode'),
            'output_topic': value('fused_topic'),
            'pointcloud2_topic': value('pointcloud2_topic'),
            'publish_pointcloud2': value('publish_pointcloud2'),
        }.items(),
    )
    point_lio_parameters = [point_lio_file]
    if gravity_file:
        point_lio_parameters.append(gravity_file)
    point_lio_parameters.append({'common.lid_topic': value('fused_topic'), 'common.imu_topic': imu_topic})
    point_lio = Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='point_lio',
        namespace=namespace,
        parameters=point_lio_parameters,
        output='screen',
    )
    return [fusion, point_lio]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('mode', default_value='auto', choices=['single', 'dual', 'auto']),
        DeclareLaunchArgument('fusion_params_file', default_value=''),
        DeclareLaunchArgument('point_lio_params_file', default_value=''),
        DeclareLaunchArgument('point_lio_gravity_params_file', default_value=''),
        DeclareLaunchArgument('fused_topic', default_value='livox/lidar_fused'),
        DeclareLaunchArgument('pointcloud2_topic', default_value=''),
        DeclareLaunchArgument('publish_pointcloud2', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('imu_topic', default_value='livox/imu'),
        OpaqueFunction(function=launch_experiment),
    ])
