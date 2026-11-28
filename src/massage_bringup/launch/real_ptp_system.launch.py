import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _default_config_path():
    return os.environ.get(
        "JAKA_REAL_PTP_CONFIG",
        os.path.join(
            get_package_share_directory("massage_bringup"),
            "config",
            "real_ptp.yaml",
        ),
    )


def _load_config(path):
    try:
        with open(path, encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(f"无法读取实机 PTP 配置 {path}: {error}") from error
    if not isinstance(config, dict):
        raise RuntimeError("实机 PTP 配置必须是 YAML 映射")
    return config


def _boolean(config, name):
    value = config.get(name)
    if not isinstance(value, bool):
        raise RuntimeError(f"bringup.{name} 必须为 true 或 false")
    return "true" if value else "false"


def _launch_setup(context):
    config_path = LaunchConfiguration("config_file").perform(context)
    config = _load_config(config_path)
    robot_ip = config.get("robot_ip")
    if not isinstance(robot_ip, str) or not robot_ip.strip():
        raise RuntimeError("robot_ip 必须是非空字符串")
    bringup = config.get("bringup")
    if not isinstance(bringup, dict):
        raise RuntimeError("配置缺少 bringup 映射")

    real_launch = os.path.join(
        get_package_share_directory("massage_bringup"),
        "launch",
        "real.launch.py",
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(real_launch),
            launch_arguments={
                "robot_ip": robot_ip.strip(),
                "driver_parameters_file": LaunchConfiguration("driver_parameters_file"),
                "use_massage_head": LaunchConfiguration("use_massage_head"),
                "connect": _boolean(bringup, "connect"),
                "auto_login": _boolean(bringup, "auto_login"),
                "start_move_group": _boolean(bringup, "start_move_group"),
                "use_rviz": _boolean(bringup, "use_rviz"),
                "auto_home": _boolean(bringup, "auto_home"),
                "native_world_wrench_confirmed": LaunchConfiguration("native_world_wrench_confirmed"),
                "guarded_position_enabled": LaunchConfiguration("guarded_position_enabled"),
                "native_force_online_damping_enabled": LaunchConfiguration("native_force_online_damping_enabled"),
                "native_force_damping_request_max_age_s": LaunchConfiguration("native_force_damping_request_max_age_s"),
                "native_force_damping_operation_timeout_s": LaunchConfiguration("native_force_damping_operation_timeout_s"),
            }.items(),
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_massage_head", default_value="false", description="与命名姿态入口一致，当前默认裸法兰"),
            DeclareLaunchArgument("native_world_wrench_confirmed",default_value="false"),
            DeclareLaunchArgument("guarded_position_enabled", default_value="false"),
            DeclareLaunchArgument("driver_parameters_file", default_value=os.path.join(
                get_package_share_directory("massage_bringup"), "config", "driver_feedback.yaml")),
            DeclareLaunchArgument("native_force_online_damping_enabled", default_value="false"),
            DeclareLaunchArgument("native_force_damping_request_max_age_s", default_value="0.2"),
            DeclareLaunchArgument("native_force_damping_operation_timeout_s", default_value="0.2"),
            DeclareLaunchArgument(
                "config_file",
                default_value=_default_config_path(),
                description="实机 PTP 配置文件",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
