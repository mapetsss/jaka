import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _boolean(context, name):
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value in ("true", "1", "yes", "on"):
        return True
    if value in ("false", "0", "no", "off"):
        return False
    raise RuntimeError(f"{name} 必须为布尔值")


def _float(context, name):
    value = float(LaunchConfiguration(name).perform(context))
    if not math.isfinite(value):
        raise RuntimeError(f"{name} 必须为有限数值")
    return value


def _launch_setup(context):
    backend = LaunchConfiguration("backend").perform(context).strip().lower()
    if backend not in ("mujoco", "real"):
        raise RuntimeError("backend 只支持 mujoco 或 real")

    tool_text = LaunchConfiguration("use_massage_head").perform(context).lower()
    if tool_text not in ("auto", "true", "false"):
        raise RuntimeError("use_massage_head 必须为 auto、true 或 false")
    use_head = backend == "mujoco" if tool_text == "auto" else tool_text == "true"
    execute = _boolean(context, "execute")
    if backend == "real" and execute and not _boolean(
        context, "real_execution_confirmed"
    ):
        raise RuntimeError(
            "真机执行要求 real_execution_confirmed:=true；只规划不需要确认"
        )

    target_name = LaunchConfiguration("target_name").perform(context).strip()
    raw_target = LaunchConfiguration("target_joint_positions").perform(context)
    try:
        target = yaml.safe_load(raw_target)
    except yaml.YAMLError as error:
        raise RuntimeError("target_joint_positions 不是有效的 YAML 数组") from error
    if not isinstance(target, list):
        raise RuntimeError("target_joint_positions 必须是 YAML 数组")
    if target_name:
        if target_name not in ("start", "work", "start_via_work"):
            raise RuntimeError(
                "target_name 只支持 start、work 或 start_via_work"
            )
        if target_name == "start_via_work" and not execute:
            raise RuntimeError("start_via_work 是分段执行入口，要求 execute:=true")
        if target:
            raise RuntimeError(
                "target_name 与 target_joint_positions 不能同时设置"
            )
    elif (
        len(target) != 6
        or any(
            isinstance(value, bool) or not isinstance(value, (int, float))
            for value in target
        )
        or any(not math.isfinite(float(value)) for value in target)
    ):
        raise RuntimeError(
            "必须设置 target_name:=start/work/start_via_work，或提供包含六个有限关节角的 "
            "target_joint_positions 数组（单位 rad）"
        )
    target = [float(value) for value in target]

    robot_xacro = os.path.join(
        get_package_share_directory("massage_description"),
        "urdf",
        "jaka_s5_massage.urdf.xacro",
    )
    semantic_file = os.path.join(
        get_package_share_directory("massage_description"),
        "config",
        "jaka_s5_massage.srdf",
    )
    joint_limits_file = (
        "config/joint_limits_real.yaml"
        if backend == "real"
        else "config/joint_limits_sim.yaml"
    )
    moveit_config = (
        MoveItConfigsBuilder("jaka_s5", package_name="jaka_s5_moveit_config")
        .robot_description(
            file_path=robot_xacro,
            mappings={
                "use_rviz_sim": "false",
                "use_massage_head": "true" if use_head else "false",
            },
        )
        .robot_description_semantic(file_path=semantic_file)
        .joint_limits(file_path=joint_limits_file)
        .to_moveit_configs()
    )

    node_parameters = {
        "backend": backend,
        "use_massage_head": use_head,
        "use_sim_time": backend == "mujoco",
        "execute": execute,
        "target_name": target_name,
        "planning_attempts": int(
            LaunchConfiguration("planning_attempts").perform(context)
        ),
        "velocity_scale": _float(context, "velocity_scale"),
        "acceleration_scale": _float(context, "acceleration_scale"),
        "planning_timeout": _float(context, "planning_timeout"),
        "execution_timeout_margin": _float(
            context, "execution_timeout_margin"
        ),
        "joint_state_timeout": _float(context, "joint_state_timeout"),
        "maximum_joint_travel": _float(context, "maximum_joint_travel"),
        "endpoint_tolerance": _float(context, "endpoint_tolerance"),
        "native_ptp_max_speed": _float(context, "native_ptp_max_speed"),
        "native_ptp_max_acceleration": _float(
            context, "native_ptp_max_acceleration"
        ),
        "rapid_rate": _float(context, "rapid_rate"),
    }
    if target:
        node_parameters["target_joint_positions"] = target

    return [
        Node(
            package="massage_bringup",
            executable="ptp_joint_move",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                node_parameters,
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("backend", default_value="mujoco"),
            DeclareLaunchArgument("use_massage_head", default_value="auto", description="auto: 实机裸法兰，MuJoCo保留虚拟按摩头；须与系统模型一致"),
            DeclareLaunchArgument("target_name", default_value=""),
            DeclareLaunchArgument("target_joint_positions", default_value="[]"),
            DeclareLaunchArgument("execute", default_value="false"),
            DeclareLaunchArgument("real_execution_confirmed", default_value="false"),
            DeclareLaunchArgument("planning_attempts", default_value="3"),
            DeclareLaunchArgument("velocity_scale", default_value="0.10"),
            DeclareLaunchArgument("acceleration_scale", default_value="0.10"),
            DeclareLaunchArgument("planning_timeout", default_value="5.0"),
            DeclareLaunchArgument(
                "execution_timeout_margin", default_value="5.0"
            ),
            DeclareLaunchArgument("joint_state_timeout", default_value="3.0"),
            DeclareLaunchArgument("maximum_joint_travel", default_value="2.1"),
            DeclareLaunchArgument("endpoint_tolerance", default_value="0.002"),
            DeclareLaunchArgument("native_ptp_max_speed", default_value="0.20"),
            DeclareLaunchArgument(
                "native_ptp_max_acceleration", default_value="0.50"
            ),
            DeclareLaunchArgument(
                "rapid_rate",
                default_value="1.0",
                description="JAKA SDK 全局速度倍率，范围 (0, 1]",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
