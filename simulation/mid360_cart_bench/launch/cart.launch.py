"""Start the fixed cart world and stock Nav2 with single or dual snapshots."""
from pathlib import Path
import xml.etree.ElementTree as ET
from tempfile import NamedTemporaryFile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    mode = LaunchConfiguration('mode').perform(context)
    world = Path(get_package_share_directory('mid360_cart_bench')) / 'worlds/cart.sdf'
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
    contact = '/world/cart_bench/model/cart/link/base_link/sensor/bumper/contact'
    bridges = ['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
               '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
               '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
               '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
               f'{contact}@ros_gz_interfaces/msg/Contacts[ignition.msgs.Contacts']
    bridges.extend(f'/bench/{s}/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked'
                   for s in ['upper', 'lower'])
    return [
        ExecuteProcess(cmd=['ign', 'gazebo', '-s', '-r', '--headless-rendering', str(world)],
                       output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridges,
             remappings=[(contact, '/bench/bumper')]),
        Node(package='mid360_cart_bench', executable='cart_snapshot',
             parameters=[{'mode': mode, 'upper_height': heights['upper'],
                          'lower_height': heights['lower'], 'use_sim_time': True}]),
        *[Node(package='tf2_ros', executable='static_transform_publisher',
               arguments=['--z', str(z), '--frame-id', 'base_link', '--child-frame-id', sensor])
          for sensor, z in heights.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav / 'launch/navigation_launch.py')),
                                 launch_arguments={'use_sim_time': 'true', 'params_file': out.name,
                                                   'log_level': 'warn'}.items()),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: Path(out.name).unlink(missing_ok=True))])),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('mode', choices=['single', 'dual'],
                                                     default_value='single'),
                              OpaqueFunction(function=start)])
