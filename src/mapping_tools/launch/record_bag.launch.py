"""Record the point clouds, odometry and static TF used by bag_to_pcd."""

from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    output = root / "data" / "bags" / datetime.now().strftime("mapping_%Y%m%d_%H%M%S")
    return LaunchDescription([
        DeclareLaunchArgument(
            "output", default_value=str(output),
            description="Output bag directory; must not already exist",
        ),
        ExecuteProcess(
            cmd=[
                "ros2", "bag", "record",
                "--storage", "sqlite3",
                "--output", LaunchConfiguration("output"),
                "--qos-profile-overrides-path", str(root / "config" / "record_bag_qos.yaml"),
                "/registered_scan", "/odometry", "/tf_static",
            ],
            output="screen",
            sigterm_timeout="15",
            sigkill_timeout="15",
        ),
    ])
