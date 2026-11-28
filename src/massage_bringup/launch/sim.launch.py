"""Headless MuJoCo simulation with the standard MoveIt action interface."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("massage_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("simulation_domain_id", default_value="71"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("use_mujoco_viewer", default_value="false"),
        DeclareLaunchArgument("tcp_diagnostic_publish_period", default_value="0.05"),
        DeclareLaunchArgument("config_path", default_value=""),
        DeclareLaunchArgument("initial_positions_file", default_value=os.path.join(
            get_package_share_directory("jaka_s5_moveit_config"),
            "config", "initial_positions.yaml")),
        DeclareLaunchArgument("allow_trajectory_execution", default_value="true"),
        DeclareLaunchArgument("run_demo", default_value="false"),
        DeclareLaunchArgument("test_mode", default_value="normal"),
        DeclareLaunchArgument("joint_error_tolerance", default_value="0.01"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "mujoco_sim.launch.py")),
            launch_arguments={
                "use_prone_mannequin": "false",
                **{name: LaunchConfiguration(name) for name in (
                    "simulation_domain_id", "use_rviz", "use_mujoco_viewer", "config_path",
                    "initial_positions_file", "allow_trajectory_execution",
                    "tcp_diagnostic_publish_period")},
            }.items()),
        TimerAction(period=7.0, condition=IfCondition(LaunchConfiguration("run_demo")), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, "launch", "minimal_task_demo.launch.py")),
                launch_arguments={name: LaunchConfiguration(name) for name in (
                    "test_mode", "joint_error_tolerance")}.items()),
        ]),
    ])
