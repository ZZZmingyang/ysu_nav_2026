from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    share = Path(get_package_share_directory("mid360_agras_driver"))
    entry = share / "launch" / Path(__file__).name
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(entry)))])
