import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def typed(name, value_type):
    return ParameterValue(LaunchConfiguration(name), value_type=value_type)


def generate_launch_description():
    bringup = get_package_share_directory("massage_bringup")
    description = get_package_share_directory("massage_description")
    initial_positions = os.path.join(
        description, "config", "initial_positions_massage_standby.yaml")
    robot_xacro = os.path.join(
        description, "urdf", "jaka_s5_massage.urdf.xacro")
    semantic_file = os.path.join(
        description, "config", "jaka_s5_massage.srdf")
    moveit_config = (
        MoveItConfigsBuilder("jaka_s5", package_name="jaka_s5_moveit_config")
        .robot_description(
            file_path=robot_xacro,
            mappings={
                "use_rviz_sim": "false",
                "use_massage_head": "true",
                "initial_positions_file": initial_positions,
            },
        )
        .robot_description_semantic(file_path=semantic_file)
        .joint_limits(file_path="config/joint_limits_sim.yaml")
        .to_moveit_configs()
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, "launch", "sim.launch.py")),
        launch_arguments={
            "simulation_domain_id": LaunchConfiguration("simulation_domain_id"),
            "use_rviz": LaunchConfiguration("use_rviz"),
            "use_mujoco_viewer": LaunchConfiguration("use_mujoco_viewer"),
            "tcp_diagnostic_publish_period": LaunchConfiguration(
                "tcp_diagnostic_publish_period"),
            "run_demo": "false",
            "allow_trajectory_execution": "true",
            "initial_positions_file": initial_positions,
        }.items(),
    )
    node = Node(
        package="massage_task",
        executable="technique_task_sim_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": True,
                "planning_attempts": typed("planning_attempts", int),
                "deduplicate_deterministic_ptp": typed(
                    "deduplicate_deterministic_ptp", bool),
                "free_space_velocity_scale": typed(
                    "free_space_velocity_scale", float),
                "free_space_acceleration_scale": typed(
                    "free_space_acceleration_scale", float),
                "inter_segment_acceleration_scale": typed(
                    "inter_segment_acceleration_scale", float),
                "enable_whole_task_preplanning": typed(
                    "enable_whole_task_preplanning", bool),
                "whole_task_planning_timeout": typed(
                    "whole_task_planning_timeout", float),
                "native_ptp_max_speed": typed("native_ptp_max_speed", float),
                "native_ptp_max_acceleration": typed(
                    "native_ptp_max_acceleration", float),
                "work_ready_clearance": typed("work_ready_clearance", float),
                "planning_timeout": typed("planning_timeout", float),
                "execution_margin": typed("execution_margin", float),
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("simulation_domain_id", default_value="71"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("use_mujoco_viewer", default_value="false"),
        DeclareLaunchArgument(
            "tcp_diagnostic_publish_period", default_value="0.05"),
        DeclareLaunchArgument("planning_attempts", default_value="5"),
        DeclareLaunchArgument("deduplicate_deterministic_ptp", default_value="true"),
        DeclareLaunchArgument("free_space_velocity_scale", default_value="1.0"),
        DeclareLaunchArgument(
            "free_space_acceleration_scale", default_value="0.60"),
        DeclareLaunchArgument(
            "inter_segment_acceleration_scale", default_value="0.40"),
        DeclareLaunchArgument(
            "enable_whole_task_preplanning", default_value="false"),
        DeclareLaunchArgument(
            "whole_task_planning_timeout", default_value="120.0"),
        DeclareLaunchArgument("native_ptp_max_speed", default_value="1.0"),
        DeclareLaunchArgument(
            "native_ptp_max_acceleration", default_value="0.60"),
        DeclareLaunchArgument("work_ready_clearance", default_value="0.05"),
        DeclareLaunchArgument("planning_timeout", default_value="8.0"),
        DeclareLaunchArgument("execution_margin", default_value="8.0"),
        simulation,
        TimerAction(period=9.0, actions=[node]),
    ])
