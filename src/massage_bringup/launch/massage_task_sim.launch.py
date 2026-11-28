import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def typed(name, value_type):
    return ParameterValue(LaunchConfiguration(name), value_type=value_type)


def validate_mode(context):
    if LaunchConfiguration("execution_mode").perform(context) not in ("plan_only", "free_space"):
        raise RuntimeError(
            "MuJoCo task entry supports plan_only/free_space only. "
            "Use the dedicated MuJoCo contact-task fixture for contact; "
            "the retired controller demo is not a physical contact backend.")
    return []


def generate_launch_description():
    bringup = get_package_share_directory("massage_bringup")
    description = get_package_share_directory("massage_description")
    initial_positions = os.path.join(
        description, "config", "initial_positions_massage_standby.yaml"
    )
    robot_xacro = os.path.join(
        description, "urdf", "jaka_s5_massage.urdf.xacro"
    )
    semantic_file = os.path.join(
        description, "config", "jaka_s5_massage.srdf"
    )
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
            os.path.join(bringup, "launch", "sim.launch.py")
        ),
        launch_arguments={
            "use_rviz": LaunchConfiguration("use_rviz"),
            "run_demo": "false",
            "allow_trajectory_execution": "true",
            "initial_positions_file": initial_positions,
            "config_path": "",
            "use_mujoco_viewer": LaunchConfiguration("use_mujoco_viewer"),
        }.items(),
    )
    demo = Node(
        package="massage_task",
        executable="massage_task_sim_demo",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": True,
                "execution_mode": LaunchConfiguration("execution_mode"),
                "technique": LaunchConfiguration("technique"),
                "planning_attempts": typed("planning_attempts", int),
                "work_ready_clearance": typed("work_ready_clearance", float),
                "maximum_tool_axis_error_degrees": typed(
                    "maximum_tool_axis_error_degrees", float
                ),
                "push_length": typed("push_length", float),
                "push_repetitions": typed("push_repetitions", int),
                "press_hold_duration": typed("press_hold_duration", float),
                "press_cycles": typed("press_cycles", int),
                "knead_cycles": typed("knead_cycles", int),
            },
        ],
    )
    delayed_demo = TimerAction(
        period=LaunchConfiguration("startup_delay"), actions=[demo]
    )
    shutdown = RegisterEventHandler(
        OnProcessExit(
            target_action=demo,
            on_exit=[EmitEvent(event=Shutdown(reason="massage task test completed"))],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument("simulation_domain_id", default_value="71"),
        DeclareLaunchArgument("execution_mode", default_value="plan_only"),
        DeclareLaunchArgument("technique", default_value="push"),
        DeclareLaunchArgument("planning_attempts", default_value="5"),
        DeclareLaunchArgument("work_ready_clearance", default_value="0.05"),
        DeclareLaunchArgument(
            "maximum_tool_axis_error_degrees", default_value="3.0"
        ),
        DeclareLaunchArgument("push_length", default_value="0.08"),
        DeclareLaunchArgument("push_repetitions", default_value="3"),
        DeclareLaunchArgument("press_hold_duration", default_value="0.0"),
        DeclareLaunchArgument("press_cycles", default_value="3"),
        DeclareLaunchArgument("knead_cycles", default_value="3"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("use_mujoco_viewer", default_value="false"),
        DeclareLaunchArgument("startup_delay", default_value="9.0"),
        SetEnvironmentVariable(
            "ROS_DOMAIN_ID", LaunchConfiguration("simulation_domain_id")
        ),
        OpaqueFunction(function=validate_mode),
        simulation,
        delayed_demo,
        shutdown,
    ])
