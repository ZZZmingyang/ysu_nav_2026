from ipaddress import IPv4Address
from math import isfinite
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DRIVER = "mid360_agras_driver"
DEVICE_PARAMETERS = {
    "lidar_ip": str, "host_ip": str,
    "cmd_port": int, "point_port": int, "imu_port": int, "discover_port": int,
    "discover_sec": float, "fov_start": int, "fov_stop": int,
    "line_num": int, "max_range": float, "passive": bool,
    "auto_sampling": bool, "configure_dest": bool, "publish_fill": bool, "standby_on_exit": bool,
}
ROS_PARAMETERS = {
    "xfer_format": int, "publish_freq": float, "multi_topic": int, "data_src": int,
    "output_data_type": int, "frame_id": str, "imu_frame_id": str, "timestamp_source": str,
    "lidar_topic": str, "imu_topic": str,
}


def parse_bool(value):
    if value.lower() not in ("true", "false"):
        raise ValueError(f"需要 true 或 false，收到 {value!r}")
    return value.lower() == "true"


def read_params(path):
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    try:
        params = data["/**"]["ros__parameters"]
    except (KeyError, TypeError) as error:
        raise ValueError(f"{path} 需要 /** → ros__parameters") from error
    if not isinstance(params, dict):
        raise ValueError(f"{path} 的 ros__parameters 必须是参数映射")
    return dict(params)


def read_device_params(path, example):
    try:
        config = read_params(path)
    except ValueError as error:
        raise ValueError(
            f"user_config_path 需要 Agras 设备 YAML（参照 {example}）。"
            "请将零售 MID360 SDK2 JSON 中的 IP 迁移到 Agras YAML，并使用 Agras UDP 端口。"
        ) from error

    # Support device YAML files from before the unified driver.
    legacy_ros_keys = {"custom_msg_type", "topic_prefix", "pointcloud_topic"}
    unsupported = config.keys() - DEVICE_PARAMETERS.keys() - ROS_PARAMETERS.keys() - legacy_ros_keys
    if unsupported:
        raise ValueError(f"user_config_path 含有不支持的设备参数 {sorted(unsupported)}")
    return {name: config[name] for name in DEVICE_PARAMETERS if name in config}


def build(default_xfer, default_rviz):
    share = Path(get_package_share_directory(DRIVER))
    default_device = share / "config" / "MID360_agras.yaml"
    default_ros = share / "config" / "MID360_ros.yaml"
    parameters = {**DEVICE_PARAMETERS, **ROS_PARAMETERS}

    def setup(context):
        def value(name):
            return LaunchConfiguration(name).perform(context)

        params = read_device_params(default_device, default_device)
        device_path = Path(value("user_config_path"))
        if device_path != default_device:
            params.update(read_device_params(device_path, default_device))
        ros_config = read_params(default_ros)
        ros_path = Path(value("params_file"))
        if ros_path != default_ros:
            ros_config.update(read_params(ros_path))
        unsupported = ros_config.keys() - parameters.keys()
        if unsupported:
            raise ValueError(
                f"params_file 含有不支持的参数 {sorted(unsupported)}。"
                "旧 topic_prefix 请改为 namespace，点云类型由 xfer_format=0/1 选择。"
            )
        params.update(ros_config)
        for name, kind in parameters.items():
            argument = value(name)
            if argument != "":
                parse = parse_bool if kind is bool else kind
                params[name] = parse(argument)
            if name not in params:
                continue
            if kind is float and type(params[name]) in (int, float):
                params[name] = float(params[name])
                if not isfinite(params[name]):
                    raise ValueError(f"{name} 必须是有限数值")
            elif type(params[name]) is not kind:
                raise ValueError(f"{name} 的参数类型无效")

        lidar_ip = IPv4Address(params["lidar_ip"])
        IPv4Address(params["host_ip"])
        for port in ("cmd_port", "point_port", "imu_port", "discover_port"):
            if not 1 <= params[port] <= 65535:
                raise ValueError(f"{port} 必须在 1 到 65535 之间")
        xfer = params.setdefault("xfer_format", default_xfer)
        multi_topic = params.get("multi_topic", 0)
        if xfer not in (0, 1) or multi_topic not in (0, 1):
            raise ValueError("需要 xfer_format=0/1 和 multi_topic=0/1")
        if params.get("data_src", 0) != 0 or params.get("output_data_type", 0) != 0:
            raise ValueError("仅支持实时 UDP 输入 data_src=0 和 ROS 发布 output_data_type=0")
        if params.get("timestamp_source", "host") not in ("host", "device"):
            raise ValueError("timestamp_source 必须是 host 或 device")
        if params["line_num"] != 4:
            raise ValueError("MID360 的 line_num 必须为 4")

        show_rviz = parse_bool(value("rviz"))
        if show_rviz and xfer != 0:
            raise ValueError("RViz 需要 PointCloud2，使用 xfer_format:=0")

        namespace = value("namespace") or None
        shutdown_on_exit = parse_bool(value("shutdown_on_exit"))
        actions = [
            Node(
                package=DRIVER,
                executable="mid360_agras_driver_node",
                name=DRIVER,
                namespace=namespace,
                output="screen",
                parameters=[params],
                on_exit=[Shutdown(reason="Agras 驱动已退出")] if shutdown_on_exit else None,
            )
        ]
        if show_rviz:
            topic = params.get("lidar_topic", "livox/lidar")
            if multi_topic:
                topic += "_" + str(lidar_ip).replace(".", "_")
            actions.append(Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                namespace=namespace,
                output="screen",
                arguments=["-d", str(share / "rviz" / "mid360.rviz"),
                           "-f", params.get("frame_id", "livox_frame")],
                remappings=[("/livox/lidar", topic)],
            ))
        return actions

    arguments = [
        DeclareLaunchArgument("user_config_path", default_value=str(default_device),
                              description="Agras 设备及 UDP 设置 YAML"),
        DeclareLaunchArgument("params_file", default_value=str(default_ros), description="ROS 参数 YAML"),
        DeclareLaunchArgument("rviz", default_value="true" if default_rviz else "false"),
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("shutdown_on_exit", default_value="true", choices=["true", "false"],
                              description="Agras 驱动退出时是否关闭整个 Launch"),
    ]
    arguments.extend(DeclareLaunchArgument(name, default_value="") for name in parameters)
    return LaunchDescription(arguments + [OpaqueFunction(function=setup)])
