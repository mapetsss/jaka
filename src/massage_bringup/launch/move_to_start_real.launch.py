import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _default_config_path():
    return os.environ.get(
        "JAKA_REAL_PTP_CONFIG",
        os.path.join(
            get_package_share_directory("massage_bringup"),
            "config",
            "real_ptp.yaml",
        ),
    )


def _load_motion_config(path):
    try:
        with open(path, encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(f"无法读取实机 PTP 配置 {path}: {error}") from error
    if not isinstance(config, dict):
        raise RuntimeError("实机 PTP 配置必须是 YAML 映射")
    motion = config.get("move_to_start")
    if not isinstance(motion, dict):
        raise RuntimeError("配置缺少 move_to_start 映射")
    return motion


def _launch_setup(context):
    target = LaunchConfiguration("target").perform(context).strip().lower()
    if target not in ("start", "work", "start_via_work"):
        raise RuntimeError("target 只支持 start、work 或 start_via_work")

    execute_text = LaunchConfiguration("execute").perform(context).lower()
    if execute_text not in ("true", "false"):
        raise RuntimeError("execute 必须为 true 或 false")
    use_head_text = LaunchConfiguration("use_massage_head").perform(context).lower()
    if use_head_text not in ("true", "false"):
        raise RuntimeError("use_massage_head 必须为 true 或 false")
    use_head = use_head_text == "true"

    motion = _load_motion_config(
        LaunchConfiguration("config_file").perform(context)
    )
    speed_text = LaunchConfiguration("speed").perform(context).strip()
    acceleration_text = (
        LaunchConfiguration("acceleration").perform(context).strip()
    )
    rapid_rate_text = LaunchConfiguration("rapid_rate").perform(context).strip()
    try:
        speed = float(speed_text if speed_text else motion["speed"])
        acceleration = float(
            acceleration_text if acceleration_text else motion["acceleration"]
        )
        rapid_rate = float(
            rapid_rate_text if rapid_rate_text else motion["rapid_rate"]
        )
    except KeyError as error:
        raise RuntimeError(f"move_to_start 配置缺少 {error.args[0]}") from error
    except (TypeError, ValueError) as error:
        raise RuntimeError(
            "speed、acceleration 和 rapid_rate 必须是数值"
        ) from error

    if not math.isfinite(speed) or not 0.0 < speed <= 1.0:
        raise RuntimeError("speed 必须在 (0, 1.0] rad/s 内")
    if not math.isfinite(acceleration) or not 0.0 < acceleration <= 5.0:
        raise RuntimeError("acceleration 必须在 (0, 5.0] rad/s^2 内")
    if not math.isfinite(rapid_rate) or not 0.0 < rapid_rate <= 1.0:
        raise RuntimeError("rapid_rate 必须在 (0, 1] 内")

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
    moveit_config = (
        MoveItConfigsBuilder("jaka_s5", package_name="jaka_s5_moveit_config")
        .robot_description(
            file_path=robot_xacro,
            mappings={
                "use_rviz_sim": "false",
                "use_massage_head": use_head_text,
            },
        )
        .robot_description_semantic(file_path=semantic_file)
        .joint_limits(file_path="config/joint_limits_real.yaml")
        .to_moveit_configs()
    )

    return [
        Node(
            package="massage_bringup",
            executable="ptp_joint_move",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                {
                    "backend": "real",
                    "use_sim_time": False,
                    "target_name": target,
                    "execute": execute_text == "true",
                    "use_massage_head": use_head,
                    "velocity_scale": 1.0,
                    "acceleration_scale": 1.0,
                    "native_ptp_max_speed": speed,
                    "native_ptp_max_acceleration": acceleration,
                    "rapid_rate": rapid_rate,
                    "planning_attempts": 3,
                    "planning_timeout": 10.0,
                    "execution_timeout_margin": 15.0,
                    "joint_state_timeout": 10.0,
                    "maximum_joint_travel": 2.1,
                    "endpoint_tolerance": 0.002,
                },
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=_default_config_path(),
                description="实机 PTP 配置文件",
            ),
            DeclareLaunchArgument("use_massage_head", default_value="false", description="工具模型，须与系统启动参数一致；当前未安装工具"),
            DeclareLaunchArgument(
                "target",
                default_value="start",
                description="目标姿态：start、work 或 start_via_work",
            ),
            DeclareLaunchArgument(
                "speed",
                default_value="",
                description="临时覆盖最大关节速度；留空则读取配置文件",
            ),
            DeclareLaunchArgument(
                "acceleration",
                default_value="",
                description="临时覆盖最大关节加速度；留空则读取配置文件",
            ),
            DeclareLaunchArgument(
                "rapid_rate",
                default_value="",
                description="临时覆盖 JAKA SDK 全局速度倍率；留空则读取配置文件",
            ),
            DeclareLaunchArgument(
                "execute",
                default_value="false",
                description="必须显式设为 true 才执行真机运动",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
