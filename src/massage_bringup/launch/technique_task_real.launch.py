import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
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
        .joint_limits(file_path="config/joint_limits_real.yaml")
        .to_moveit_configs()
    )
    real_system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, "launch", "real_ptp_system.launch.py")),
        condition=IfCondition(LaunchConfiguration("start_real_system")),
        launch_arguments={
            "native_world_wrench_confirmed": LaunchConfiguration("native_world_wrench_confirmed"),
            "guarded_position_enabled": LaunchConfiguration("enable_guarded_press_backend"),
            "config_file": LaunchConfiguration("config_file"),
            "driver_parameters_file": LaunchConfiguration("driver_parameters_file"),
            "use_massage_head": "true",
        }.items(),
    )
    node = Node(
        package="massage_task",
        executable="technique_task_real_node",
        output="screen",
        parameters=[
            LaunchConfiguration("press_force_profile_file"),
            LaunchConfiguration("motion_flow_config_file"),
            LaunchConfiguration("contact_defaults_file"),
            LaunchConfiguration("contact_geometry_file"),
            moveit_config.to_dict(),
            moveit_config.robot_description_kinematics,
            {
                "use_massage_head": True,
                "planning_attempts": typed("planning_attempts", int),
                "deduplicate_deterministic_ptp": typed(
                    "deduplicate_deterministic_ptp", bool),
                "planning_timeout": typed("planning_timeout", float),
                "execution_timeout_margin": typed(
                    "execution_timeout_margin", float),
                "robot_state_timeout": typed("robot_state_timeout", float),
                "native_ptp_max_speed": typed("native_ptp_max_speed", float),
                "native_ptp_max_acceleration": typed(
                    "native_ptp_max_acceleration", float),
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
                "native_cartesian_max_speed_mm_s": typed(
                    "native_cartesian_max_speed_mm_s", float),
                "native_cartesian_max_acceleration_mm_s2": typed(
                    "native_cartesian_max_acceleration_mm_s2", float),
                "readiness_timeout": typed("readiness_timeout", float),
                "work_ready_clearance": typed("work_ready_clearance", float),
                "direct_joint_transfer": typed("direct_joint_transfer", bool),
                "return_to_standby": typed("return_to_standby", bool),
                "enable_native_force_backend": typed(
                    "enable_native_force_backend", bool),
                "enable_guarded_press_backend": typed(
                    "enable_guarded_press_backend", bool),
                "contact_wrench_topic": LaunchConfiguration("contact_wrench_topic"),
                "contact_wrench_frame": LaunchConfiguration("contact_wrench_frame"),
                "native_force_damping": typed("native_force_damping", float),
                "native_force_rebound": typed("native_force_rebound", float),
            },
        ],
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=os.path.join(
                bringup, "config", "real_ptp.yaml")),
        DeclareLaunchArgument(
            "start_real_system", default_value="false",
            description="无现有真机系统时才设为true，禁止重复启动驱动"),
        DeclareLaunchArgument("native_world_wrench_confirmed",default_value="false"),
        DeclareLaunchArgument("driver_parameters_file", default_value=os.path.join(
            bringup, "config", "driver_feedback.yaml")),
        DeclareLaunchArgument(
            "motion_flow_config_file",
            default_value=os.path.join(bringup, "config", "motion_flow.yaml")),
        DeclareLaunchArgument("contact_defaults_file", default_value=os.path.join(
            bringup, "config", "contact_defaults.yaml")),
        DeclareLaunchArgument("contact_geometry_file", default_value=os.path.join(
            bringup, "config", "contact_geometry.yaml")),
        DeclareLaunchArgument("planning_attempts", default_value="5"),
        DeclareLaunchArgument("deduplicate_deterministic_ptp", default_value="true"),
        DeclareLaunchArgument("planning_timeout", default_value="60.0"),
        DeclareLaunchArgument("execution_timeout_margin", default_value="15.0"),
        DeclareLaunchArgument("robot_state_timeout", default_value="0.200"),
        DeclareLaunchArgument("native_ptp_max_speed", default_value="1.0"),
        DeclareLaunchArgument(
            "native_ptp_max_acceleration", default_value="0.60"),
        DeclareLaunchArgument("free_space_velocity_scale", default_value="1.0"),
        DeclareLaunchArgument(
            "free_space_acceleration_scale", default_value="0.60"),
        DeclareLaunchArgument(
            "inter_segment_acceleration_scale", default_value="0.40"),
        DeclareLaunchArgument(
            "enable_whole_task_preplanning", default_value="false"),
        DeclareLaunchArgument(
            "whole_task_planning_timeout", default_value="600.0"),
        DeclareLaunchArgument(
            "native_cartesian_max_speed_mm_s", default_value="500.0"),
        DeclareLaunchArgument(
            "native_cartesian_max_acceleration_mm_s2", default_value="500.0"),
        DeclareLaunchArgument("readiness_timeout", default_value="5.0"),
        DeclareLaunchArgument("work_ready_clearance", default_value="0.05"),
        DeclareLaunchArgument("direct_joint_transfer", default_value="true"),
        DeclareLaunchArgument("return_to_standby", default_value="true"),
        DeclareLaunchArgument(
            "enable_native_force_backend", default_value="false"),
        DeclareLaunchArgument(
            "enable_guarded_press_backend", default_value="false"),
        DeclareLaunchArgument(
            "contact_wrench_topic",
            default_value="/jaka_driver/wrench_world_tcp"),
        DeclareLaunchArgument(
            "contact_wrench_frame",
            default_value="massage_tool_tip_world_aligned"),
        DeclareLaunchArgument("native_force_damping", default_value="0.0"),
        DeclareLaunchArgument("native_force_rebound", default_value="0.0"),
        DeclareLaunchArgument("press_force_profile_file", default_value=os.path.join(bringup,"config","press_force_profile.uniform_200ms_20261019.yaml")),
        real_system,
        TimerAction(period=8.0, actions=[node]),
    ])
