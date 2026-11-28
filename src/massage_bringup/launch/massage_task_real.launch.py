import math
import os
import xml.etree.ElementTree as ET

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def typed(name, value_type):
    return ParameterValue(LaunchConfiguration(name), value_type=value_type)


def launch_setup(context):
    if LaunchConfiguration("execution_mode").perform(context) not in ("plan_only", "free_space"):
        raise ValueError("旧通用接触入口已退役；请使用正式组合任务的显式 press_force 请求")
    use_head = LaunchConfiguration("use_massage_head").perform(context).lower()
    if use_head not in ("true", "false"):
        raise ValueError("use_massage_head 必须为 true 或 false")
    standby = LaunchConfiguration("standby_joint_positions").perform(context)
    standby_parameters = {}
    if standby != "work":
        positions = yaml.safe_load(standby)
        if (not isinstance(positions, list) or len(positions) != 6 or
                any(type(value) not in (int, float) or not math.isfinite(value)
                    for value in positions)):
            raise ValueError("standby_joint_positions 必须为 work 或六个有限关节角（rad）")
        standby_parameters["standby_joint_positions"] = [float(v) for v in positions]
    description = get_package_share_directory("massage_description")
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
                "use_massage_head": use_head,
                "kinematic_model_file": LaunchConfiguration("kinematic_model_file").perform(context),
            },
        )
        .robot_description_semantic(file_path=semantic_file)
        .joint_limits(file_path="config/joint_limits_real.yaml")
        .to_moveit_configs()
    )

    if use_head == "false":
        semantic = ET.fromstring(moveit_config.robot_description_semantic["robot_description_semantic"])
        for element in list(semantic):
            if element.tag == "disable_collisions" and any(
                    element.get(key) == "massage_head_link" for key in ("link1", "link2")):
                semantic.remove(element)
        moveit_config.robot_description_semantic["robot_description_semantic"] = ET.tostring(semantic, encoding="unicode")

    # 此入口只装配位置任务节点；驱动及 MoveGroup 由已有真机系统提供。
    # 正式接触按压通过组合任务接口和冻结 profile 配置，不在这里装配力控。
    task = Node(
        package="massage_task",
        executable="massage_task_real_demo",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            # RobotModelLoader 需要节点本地运动学参数来实例化 IK 插件。
            moveit_config.robot_description_kinematics,
            {
                "use_sim_time": typed("use_sim_time", bool),
                "use_massage_head": use_head == "true",
                "execute": typed("execute", bool),
                "parameters_confirmed": typed("parameters_confirmed", bool),
                "execution_mode": LaunchConfiguration("execution_mode"),
                "real_ptp_backend": LaunchConfiguration("real_ptp_backend"),
                "technique": LaunchConfiguration("technique"),
                **standby_parameters,
                "planning_attempts": typed("planning_attempts", int),
                "maximum_ik_attempts": typed("maximum_ik_attempts", int),
                "maximum_unique_ik_candidates": typed(
                    "maximum_unique_ik_candidates", int
                ),
                "ik_base_timeout": typed("ik_base_timeout", float),
                "ik_timeout_per_meter": typed(
                    "ik_timeout_per_meter", float
                ),
                "ik_timeout_per_radian": typed(
                    "ik_timeout_per_radian", float
                ),
                "ik_minimum_timeout": typed("ik_minimum_timeout", float),
                "ik_maximum_timeout": typed("ik_maximum_timeout", float),
                "ik_failure_backoff_factor": typed(
                    "ik_failure_backoff_factor", float
                ),
                "direct_joint_transfer": typed("direct_joint_transfer", bool),
                "contact_x": typed("contact_x", float),
                "contact_y": typed("contact_y", float),
                "contact_z": typed("contact_z", float),
                "push_length": typed("push_length", float),
                "push_speed": typed("push_speed", float),
                "push_maximum_speed": typed("push_maximum_speed", float),
                "return_to_standby": typed("return_to_standby", bool),
                "push_repetitions": typed("push_repetitions", int),
                "press_hold_duration": typed("press_hold_duration", float),
                "press_cycles": typed("press_cycles", int),
                "press_cycle_duration": typed("press_cycle_duration", float),
                "press_maximum_speed": typed("press_maximum_speed", float),
                "knead_radius": typed("knead_radius", float),
                "knead_cycle_duration": typed("knead_cycle_duration", float),
                "knead_cycles": typed("knead_cycles", int),
                "knead_maximum_speed": typed("knead_maximum_speed", float),
                "free_space_velocity_scale": typed(
                    "free_space_velocity_scale", float
                ),
                "free_space_acceleration_scale": typed(
                    "free_space_acceleration_scale", float
                ),
                "technique_velocity_scale": typed(
                    "technique_velocity_scale", float
                ),
                "technique_acceleration_scale": typed(
                    "technique_acceleration_scale", float
                ),
                "planning_timeout": typed("planning_timeout", float),
                "execution_timeout_margin": typed(
                    "execution_timeout_margin", float
                ),
                "robot_state_timeout": typed("robot_state_timeout", float),
                "native_ptp_max_speed": typed(
                    "native_ptp_max_speed", float
                ),
                "native_ptp_max_acceleration": typed(
                    "native_ptp_max_acceleration", float
                ),
                "inter_segment_readiness_timeout": typed(
                    "inter_segment_readiness_timeout", float
                ),
                "native_cartesian_max_speed_mm_s": typed(
                    "native_cartesian_max_speed_mm_s", float
                ),
                "native_cartesian_max_acceleration_mm_s2": typed(
                    "native_cartesian_max_acceleration_mm_s2", float
                ),
                "native_cartesian_orientation_speed_rad_s": typed(
                    "native_cartesian_orientation_speed_rad_s", float
                ),
                "native_cartesian_orientation_acceleration_rad_s2": typed(
                    "native_cartesian_orientation_acceleration_rad_s2", float
                ),
                "native_cartesian_translation_tolerance_mm": typed(
                    "native_cartesian_translation_tolerance_mm", float
                ),
                "native_cartesian_rotation_tolerance_rad": typed(
                    "native_cartesian_rotation_tolerance_rad", float
                ),
            },
        ],
    )

    return [task]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("use_massage_head", default_value="true"),
        DeclareLaunchArgument("kinematic_model_file", default_value=os.path.join(
            get_package_share_directory("massage_description"), "urdf", "jaka_s5_controller.urdf")),
        DeclareLaunchArgument("execute", default_value="false"),
        DeclareLaunchArgument("parameters_confirmed", default_value="false"),
        DeclareLaunchArgument("execution_mode", default_value="plan_only"),
        DeclareLaunchArgument(
            "real_ptp_backend", default_value="native_joint_move"
        ),
        DeclareLaunchArgument("technique", default_value="push"),
        DeclareLaunchArgument(
            "standby_joint_positions", default_value="work",
            description="待机及回待机目标：work 或六轴关节角数组（rad）",
        ),
        DeclareLaunchArgument("planning_attempts", default_value="5"),
        DeclareLaunchArgument("maximum_ik_attempts", default_value="32"),
        DeclareLaunchArgument(
            "maximum_unique_ik_candidates", default_value="8"
        ),
        DeclareLaunchArgument("ik_base_timeout", default_value="0.02"),
        DeclareLaunchArgument("ik_timeout_per_meter", default_value="0.25"),
        DeclareLaunchArgument("ik_timeout_per_radian", default_value="0.05"),
        DeclareLaunchArgument("ik_minimum_timeout", default_value="0.02"),
        DeclareLaunchArgument("ik_maximum_timeout", default_value="0.50"),
        DeclareLaunchArgument(
            "ik_failure_backoff_factor", default_value="1.35"
        ),
        DeclareLaunchArgument("contact_x", default_value="nan"),
        DeclareLaunchArgument("contact_y", default_value="nan"),
        DeclareLaunchArgument("contact_z", default_value="nan"),
        DeclareLaunchArgument("push_length", default_value="0.08"),
        DeclareLaunchArgument("push_speed", default_value="0.005"),
        DeclareLaunchArgument("push_maximum_speed", default_value="0.01"),
        DeclareLaunchArgument("return_to_standby", default_value="true"),
        DeclareLaunchArgument("push_repetitions", default_value="3"),
        DeclareLaunchArgument("press_hold_duration", default_value="0.0"),
        DeclareLaunchArgument("press_cycles", default_value="3"),
        DeclareLaunchArgument("press_cycle_duration", default_value="3.0"),
        DeclareLaunchArgument("press_maximum_speed", default_value="0.010"),
        DeclareLaunchArgument("knead_radius", default_value="0.010"),
        DeclareLaunchArgument("knead_cycle_duration", default_value="8.0"),
        DeclareLaunchArgument("knead_cycles", default_value="3"),
        DeclareLaunchArgument("knead_maximum_speed", default_value="0.010"),
        DeclareLaunchArgument("direct_joint_transfer", default_value="true"),
        DeclareLaunchArgument("free_space_velocity_scale", default_value="0.15"),
        DeclareLaunchArgument(
            "free_space_acceleration_scale", default_value="0.08"
        ),
        DeclareLaunchArgument("technique_velocity_scale", default_value="0.10"),
        DeclareLaunchArgument("technique_acceleration_scale", default_value="0.10"),
        DeclareLaunchArgument("planning_timeout", default_value="60.0"),
        DeclareLaunchArgument("execution_timeout_margin", default_value="15.0"),
        DeclareLaunchArgument("robot_state_timeout", default_value="1.0"),
        DeclareLaunchArgument("native_ptp_max_speed", default_value="0.20"),
        DeclareLaunchArgument(
            "native_ptp_max_acceleration", default_value="0.50"
        ),
        DeclareLaunchArgument(
            "inter_segment_readiness_timeout", default_value="5.0"
        ),
        DeclareLaunchArgument(
            "native_cartesian_max_speed_mm_s", default_value="100.0"
        ),
        DeclareLaunchArgument(
            "native_cartesian_max_acceleration_mm_s2", default_value="500.0"
        ),
        DeclareLaunchArgument(
            "native_cartesian_orientation_speed_rad_s", default_value="0.5"
        ),
        DeclareLaunchArgument(
            "native_cartesian_orientation_acceleration_rad_s2",
            default_value="1.0",
        ),
        DeclareLaunchArgument(
            "native_cartesian_translation_tolerance_mm", default_value="1.0"
        ),
        DeclareLaunchArgument(
            "native_cartesian_rotation_tolerance_rad", default_value="0.01"
        ),
        OpaqueFunction(function=launch_setup),
    ])
