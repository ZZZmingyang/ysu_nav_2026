from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    mode = LaunchConfiguration("lidar_mode")
    agras_share = FindPackageShare("mid360_agras_driver")
    fusion_share = FindPackageShare("dual_lidar_fusion")

    # Each child has its own params_file and namespace.
    agras = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution(
                    [agras_share, "launch", "msg_MID360_launch.py"]
                )),
                launch_arguments={
                    "namespace": PathJoinSubstitution([namespace, "agras"]),
                    "user_config_path": LaunchConfiguration("agras_config"),
                    "params_file": PathJoinSubstitution(
                        [agras_share, "config", "MID360_ros.yaml"]
                    ),
                    "frame_id": "agras_mid360",
                    "timestamp_source": "device",
                    "shutdown_on_exit": "false",
                }.items(),
            ),
        ],
        condition=LaunchConfigurationNotEquals("lidar_mode", "single"),
    )
    fusion = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [fusion_share, "launch", "fusion.launch.py"]
            )),
            launch_arguments={
                "namespace": namespace,
                "mode": mode,
                "params_file": PathJoinSubstitution([fusion_share, "config", "fusion.yaml"]),
            }.items(),
        ),
    ])

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("lidar_mode", default_value="single", choices=["single", "auto", "dual"]),
        DeclareLaunchArgument(
            "agras_config",
            default_value=PathJoinSubstitution([agras_share, "config", "MID360_agras.yaml"]),
            description="Agras device YAML for dual and auto modes",
        ),
        agras,
        Node(
            package="dual_lidar_fusion",
            executable="mid360_ptp_guard",
            namespace=namespace,
            arguments=["publish", "--state", "/run/lidar-ptp/state.json",
                       "--topic", "lidar_fusion/sync_verified"],
            condition=LaunchConfigurationNotEquals("lidar_mode", "single"),
            output="screen",
        ),
        fusion,
    ])
