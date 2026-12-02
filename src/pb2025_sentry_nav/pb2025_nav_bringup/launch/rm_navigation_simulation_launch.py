# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition, LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def launch_mid360_cart(context):
    mode = LaunchConfiguration('lidar_mode').perform(context)
    simulator = Path(get_package_share_directory('rmu_gazebo_simulator'))
    world = simulator / 'resource/worlds/mid360_cart.sdf'
    nav = Path(get_package_share_directory('nav2_bringup'))
    params = yaml.safe_load((nav / 'params/nav2_params.yaml').read_text())
    # Both costmaps start free. The only way the box can enter either is a measured return.
    for scope in ['local_costmap', 'global_costmap']:
        cfg = params[scope][scope]['ros__parameters']
        cfg.update(global_frame='odom', rolling_window=True, width=10, height=10,
                   update_frequency=5.0, publish_frequency=5.0, track_unknown_space=False,
                   plugins=['obstacle_layer', 'inflation_layer'])
        layer = {'plugin': 'nav2_costmap_2d::ObstacleLayer',
                 'observation_sources': 'snapshot',
                 'snapshot': dict(topic='/bench/observations', data_type='PointCloud2',
                                  marking=True, clearing=True, min_obstacle_height=0.04,
                                  max_obstacle_height=1.0, obstacle_max_range=4.0,
                                  raytrace_max_range=4.5)}
        cfg['obstacle_layer'] = layer
        cfg['inflation_layer'].update(inflation_radius=0.7)
    controller = params['controller_server']['ros__parameters']
    controller['general_goal_checker']['xy_goal_tolerance'] = 0.10
    controller['FollowPath'] = {
        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        'desired_linear_vel': 0.26,
        'lookahead_dist': 0.35,
        'use_velocity_scaled_lookahead_dist': False,
        'rotate_to_heading_angular_vel': 0.6,
        'use_collision_detection': True,
    }
    params['bt_navigator']['ros__parameters']['global_frame'] = 'odom'
    with NamedTemporaryFile(mode='w', prefix='cart-nav-', suffix='.yaml', delete=False) as out:
        yaml.safe_dump(params, out)

    link = ET.parse(world).find(".//model[@name='cart']/link")
    heights = {s: float(link.find(f"sensor[@name='{s}']/pose").text.split()[2])
               for s in ['upper', 'lower']}
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulator / 'launch/gazebo.launch.py')),
            launch_arguments={'world_sdf_path': str(world), 'headless': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(simulator / 'config/mid360_cart_bridge.yaml')}]),
        Node(package='ign_sim_pointcloud_tool', executable='cart_snapshot',
             parameters=[{'mode': mode, 'upper_height': heights['upper'],
                          'lower_height': heights['lower'], 'use_sim_time': True}]),
        *[Node(package='tf2_ros', executable='static_transform_publisher',
               arguments=['--z', str(z), '--frame-id', 'base_link', '--child-frame-id', sensor])
          for sensor, z in heights.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav / 'launch/navigation_launch.py')),
                                 launch_arguments={'use_sim_time': 'true', 'params_file': out.name,
                                                   'namespace': '', 'use_composition': 'False',
                                                   'log_level': 'warn'}.items()),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: Path(out.name).unlink(missing_ok=True))])),
    ]


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_rviz = LaunchConfiguration("use_rviz")
    use_joy = LaunchConfiguration("use_joy")

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="red_standard_robot1",
        description="Top-level namespace",
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Whether run a SLAM. If True, it will disable small_gicp and send static tf (map->odom)",
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="rmuc_2025",
        description="Select world: 'rmul_2024' or 'rmuc_2024' or 'rmul_2025' or 'rmuc_2025'; 'mid360_cart' runs the low-obstacle test world",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "map", "simulation", "")),
            world,
            TextSubstitution(text=".yaml"),
        ],
        description="Full path to map file to load",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "pcd", "simulation", "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description="Full path to prior pcd file to load",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="True",
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "simulation", "nav2_params.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Whether to use composed bringup",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    declare_use_joy_cmd = DeclareLaunchArgument(
        "use_joy",
        default_value="False",
        description="Whether to start joystick teleoperation",
    )

    start_velodyne_convert_tool = Node(
        package="ign_sim_pointcloud_tool",
        executable="ign_sim_pointcloud_tool_node",
        name="ign_sim_pointcloud_tool",
        output="screen",
        namespace=namespace,
        parameters=[configured_params],
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
        }.items(),
    )

    joy_teleop_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "joy_teleop_launch.py")),
        condition=IfCondition(use_joy),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "joy_config_file": params_file,
        }.items(),
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_joy_cmd)
    ld.add_action(declare_use_respawn_cmd)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(DeclareLaunchArgument(
        "lidar_mode", default_value="single", choices=["single", "dual"],
        description="LiDAR input for the mid360_cart test world",
    ))
    ld.add_action(GroupAction(
        condition=LaunchConfigurationNotEquals("world", "mid360_cart"),
        scoped=False, actions=[start_velodyne_convert_tool, bringup_cmd, joy_teleop_cmd, rviz_cmd],
    ))
    ld.add_action(OpaqueFunction(
        condition=LaunchConfigurationEquals("world", "mid360_cart"), function=launch_mid360_cart,
    ))

    return ld
