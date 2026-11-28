"""Real free-space test with the tool model; no driver startup or force control."""
import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def push_speed(length_mm, rpm, acceleration):
    """Rest-to-rest trapezoid; rpm is single-stroke equivalent, not repetition."""
    if not all(math.isfinite(v) and v > 0 for v in (length_mm, rpm, acceleration)):
        raise ValueError("推法行程、频率和加速度必须为有限正数")
    if not 200 <= length_mm <= 500 or not 30 <= rpm <= 60:
        raise ValueError("推法行程为200～500mm，单程等效频率为30～60次/分钟")
    duration = 60.0 / rpm
    discriminant = duration * duration - 4.0 * length_mm / acceleration
    if discriminant < 0:
        raise ValueError("当前行程和加速度无法达到请求单程时间；请降低频率，不能忽略加减速")
    speed = 2.0 * length_mm / (duration + math.sqrt(discriminant))
    if speed > 500:
        raise ValueError("请求单程时间需要超过现有500mm/s接口上限")
    return speed, duration


def launch_setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    technique = value("technique")
    if technique not in ("press", "knead", "push"):
        raise ValueError("technique 仅支持 press、knead 或 push")
    execute = value("execute").lower()
    if execute not in ("true", "false"):
        raise ValueError("execute 必须为 true 或 false")
    use_massage_head = value("use_massage_head").lower()
    if use_massage_head not in ("true", "false"):
        raise ValueError("use_massage_head 必须为 true 或 false")
    knead = technique == "knead"
    push = technique == "push"
    with open(value(technique + "_config"), encoding="utf-8") as stream:
        profile = yaml.safe_load(stream)[technique]

    def configured(argument, key, fallback=None):
        explicit = value(argument)
        return explicit if explicit else profile.get(key, fallback)

    travel = float(configured("travel_speed", "travel_speed_mm_s", 15.0))
    travel_acceleration = float(configured("travel_acceleration_scale", "travel_acceleration_scale", 0.10))
    if not math.isfinite(travel_acceleration) or not 0 < travel_acceleration <= 1:
        raise ValueError("travel_acceleration_scale 必须在 (0, 1] 内")
    rpm = float(configured("rpm", "rpm", 60.0))
    if not math.isfinite(rpm) or not 0 < rpm <= 80:
        raise ValueError("rpm 必须在 (0, 80] 内")
    diameter_mm = float(configured("knead_diameter_mm", "diameter_mm", 25.0))
    if not math.isfinite(diameter_mm) or diameter_mm <= 0:
        raise ValueError("knead_diameter_mm 必须为有限正数，单位 mm")
    radius_mm = diameter_mm / 2.0
    circumference_mm = math.pi * diameter_mm
    # Explicit speed retains its original mm/s units and overrides rpm.
    acceleration = float(configured("acceleration", "acceleration_mm_s2"))
    if push:
        if value("speed"):
            raise ValueError("推法使用行程与rpm计算含加减速的速度，请通过rpm设置单程时间")
        length_mm = float(configured("push_length_mm", "length_mm", 200.0))
        speed, duration = push_speed(length_mm, rpm, acceleration)
    else:
        speed = float(value("speed")) if value("speed") else (circumference_mm * rpm / 60.0 if knead else float(profile["speed_mm_s"]))
    max_speed = 500.0 if knead or push else 50.0
    max_acceleration = 500.0 if knead or push else 200.0
    hold = float(configured("press_hold_duration", "hold_duration_s", 0.0))
    if not math.isfinite(hold) or not 0 <= hold <= 5 or (technique != "press" and hold != 0):
        raise ValueError("press_hold_duration为0至5秒，仅按法可非零")
    cycles = int(configured("cycles", "cycles"))
    if not all(math.isfinite(v) and v > 0 for v in (travel, speed, acceleration)):
        raise ValueError("速度和加速度必须为有限正数")
    if travel > 50 or speed > max_speed or acceleration > max_acceleration or not 1 <= cycles <= 20:
        raise ValueError(f"空间速度上限50，手法速度上限{max_speed} mm/s，加速度上限{max_acceleration} mm/s²，cycles 范围1..20")

    # The generator's nominal speed is pi*stroke/T for press, 2*pi*r/T for knead.
    # These are reference timing parameters, not measured real-controller periods.
    if not push:
        duration = math.pi * 4.0 / speed if technique == "press" else circumference_mm / speed
    arguments = {
        "use_sim_time": value("use_sim_time"),
        "technique": technique,
        "execute": execute,
        "parameters_confirmed": execute,
        "execution_mode": "free_space" if execute == "true" else "plan_only",
        "use_massage_head": use_massage_head,
        "standby_joint_positions": "work",
        "real_ptp_backend": "native_joint_move",
        "direct_joint_transfer": "true",
        # Historical air candidate, not a measured surface/contact point.
        # This wrapper fixes the mode to plan_only/free_space above.
        "contact_x": "-0.471238630147741",
        "contact_y": "0.156275068796867",
        "contact_z": "0.281381721182422",
        # This air-test route transfers with PTP. Keep its original press
        # planning scales independent of the technique's Cartesian limits.
        "free_space_velocity_scale": str(travel / 50.0),
        "free_space_acceleration_scale": str(travel_acceleration),
        # Match the real task's existing 1 rad/s ceiling for every profile.
        "native_ptp_max_speed": str(min(travel / 20.0, 1.0)),
        "native_ptp_max_acceleration": "0.60",
        "native_cartesian_max_speed_mm_s": str(max_speed),
        "native_cartesian_max_acceleration_mm_s2": str(max_acceleration),
        "technique_velocity_scale": "0.15",
        "technique_acceleration_scale": str(acceleration / max_acceleration),
        "press_cycles": str(cycles),
        "press_hold_duration": str(hold),
        "press_cycle_duration": str(duration),
        "press_maximum_speed": "0.05",
        "knead_cycles": str(cycles),
        "knead_radius": str(radius_mm / 1000.0),
        "knead_cycle_duration": str(duration),
        "knead_maximum_speed": "0.5",
    }
    if push:
        arguments.update({
            "push_length": str(length_mm / 1000.0),
            "push_speed": str(speed / 1000.0),
            "push_maximum_speed": "0.5",
            "push_repetitions": str(cycles),
            "return_to_standby": "true",
        })
    return [
        LogInfo(msg=(f"PUSH PROFILE: length={length_mm:g} mm, single stroke={duration:.3f} s, "
                     f"single-stroke equivalent rate={rpm:g}/min requested; cycles={cycles}; return to start between pushes, finish at work; "
                     f"trapezoid speed={speed:.3f} mm/s, acceleration={acceleration:g} mm/s²; not measured"
                     if push else "按法/揉法沿用既有执行配置")),
        LogInfo(msg=f"AIR TEST: {technique}, execute={execute}, travel_setting={travel}, "
                f"PTP velocity_scale={travel / 50.0}, acceleration_scale={travel_acceleration}, "
                f"technique nominal speed={speed} mm/s, acceleration={acceleration} mm/s², "
                f"cycles={cycles}, reference period={duration:.3f} s; "
                f"tool={'massage_tool_tip' if use_massage_head == 'true' else 'Link_06'}, "
                f"work, press stroke=4 mm, knead diameter={diameter_mm:g} mm; no force control"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("massage_bringup"), "launch", "massage_task_real.launch.py")),
            launch_arguments=arguments.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "use_massage_head",
            default_value="true",
            description="默认使用已安装的基座和按摩头模型；仅历史裸法兰测试设为 false",
        ),
        DeclareLaunchArgument("technique", default_value="press"),
        DeclareLaunchArgument("push_config", default_value=os.path.join(
            get_package_share_directory("massage_bringup"), "config", "push_native.yaml")),
        DeclareLaunchArgument("push_length_mm", default_value="", description="直推单程行程200～500mm，默认200mm"),
        DeclareLaunchArgument("press_config", default_value=os.path.join(
            get_package_share_directory("massage_bringup"), "config", "press_native.yaml"),
            description="按法参数配置文件；显式命令行参数优先"),
        DeclareLaunchArgument("knead_config", default_value=os.path.join(
            get_package_share_directory("massage_bringup"), "config", "knead_native.yaml"),
            description="揉法参数配置文件；显式命令行参数优先"),
        DeclareLaunchArgument("travel_speed", default_value="", description="转场速度配置；三种手法默认50；PTP按倍率映射，上限1rad/s"),
        DeclareLaunchArgument("travel_acceleration_scale", default_value="", description="转场规划加速度倍率；三种手法默认0.60"),
        DeclareLaunchArgument("press_hold_duration", default_value="", description="按法每周期到位保持0至5秒，默认0"),
        DeclareLaunchArgument("cycles", default_value="", description="重复次数1..20；默认推法3，按法/揉法10"),
        DeclareLaunchArgument("speed", default_value="", description="手法速度 mm/s；省略时按法配置8，揉法由rpm换算"),
        DeclareLaunchArgument("rpm", default_value="", description="揉法圈数/分钟；推法单程等效次数/分钟，默认30，含加减速"),
        DeclareLaunchArgument("knead_diameter_mm", default_value="", description="揉法直径 mm，默认25（半径12.5mm）；旧匀速rpm兼容入口"),
        DeclareLaunchArgument("acceleration", default_value="", description="加速度 mm/s²；默认按法60、揉法500"),
        DeclareLaunchArgument("execute", default_value="false", description="true 才实际执行；默认只规划"),
        OpaqueFunction(function=launch_setup),
    ])
