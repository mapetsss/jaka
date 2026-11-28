"""MuJoCo FT source; no controller-manager or transport bridge is needed."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("initial_positions_file", default_value=os.path.join(
            get_package_share_directory("jaka_s5_moveit_config"), "config", "initial_positions.yaml")),
        DeclareLaunchArgument("config_path", default_value=""),
        DeclareLaunchArgument("use_mujoco_viewer", default_value="false"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("massage_bringup"), "launch", "mujoco_sim.launch.py")),
            launch_arguments={
                **{name: LaunchConfiguration(name) for name in (
                    "initial_positions_file", "config_path", "use_mujoco_viewer")},
                "use_prone_mannequin": "false",
            }.items()),
    ])
