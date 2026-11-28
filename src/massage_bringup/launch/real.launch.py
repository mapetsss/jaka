import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _validate_arguments(context):
    robot_ip = LaunchConfiguration("robot_ip").perform(context).strip()
    if not robot_ip:
        raise RuntimeError(
            "robot_ip 必须显式提供，例如 robot_ip:=192.168.x.x"
        )
    auto_login = LaunchConfiguration("auto_login").perform(context).lower()
    if auto_login not in ("true", "false"):
        raise RuntimeError("auto_login 必须为 true 或 false")
    if auto_login == "true" and (
        LaunchConfiguration("connect").perform(context).lower() != "true"
    ):
        raise RuntimeError("auto_login:=true 要求 connect:=true")
    try:
        maximum_servo_step_num = int(
            LaunchConfiguration(
                "trajectory_maximum_servo_step_num"
            ).perform(context)
        )
        maximum_servo_samples = int(
            LaunchConfiguration("maximum_servo_samples").perform(context)
        )
        trajectory_goal_tolerance = float(
            LaunchConfiguration("trajectory_goal_tolerance").perform(context)
        )
        trajectory_start_tolerance = float(
            LaunchConfiguration("trajectory_start_tolerance").perform(context)
        )
        trajectory_goal_timeout = float(
            LaunchConfiguration("trajectory_goal_timeout").perform(context)
        )
        trajectory_feedback_period = float(
            LaunchConfiguration("trajectory_feedback_period").perform(context)
        )
        trajectory_status_period = float(
            LaunchConfiguration("trajectory_status_period").perform(context)
        )
        sdk_joint_velocity_period = float(
            LaunchConfiguration(
                "trajectory_sdk_joint_velocity_period"
            ).perform(context)
        )
        servo_filter_cutoff = float(
            LaunchConfiguration(
                "trajectory_servo_filter_cutoff_hz"
            ).perform(context)
        )
        servo_nlf_max_velocity = float(
            LaunchConfiguration(
                "trajectory_servo_nlf_max_velocity_deg_s"
            ).perform(context)
        )
        servo_nlf_max_acceleration = float(
            LaunchConfiguration(
                "trajectory_servo_nlf_max_acceleration_deg_s2"
            ).perform(context)
        )
        servo_nlf_max_jerk = float(
            LaunchConfiguration(
                "trajectory_servo_nlf_max_jerk_deg_s3"
            ).perform(context)
        )
        servo_foresight_max_buffer = int(
            LaunchConfiguration(
                "trajectory_servo_foresight_max_buffer"
            ).perform(context)
        )
        servo_foresight_kp = float(
            LaunchConfiguration("trajectory_servo_foresight_kp").perform(context)
        )
        maximum_queue_starvation = float(
            LaunchConfiguration(
                "trajectory_maximum_queue_starvation"
            ).perform(context)
        )
        edg_feedback_timeout = float(
            LaunchConfiguration("trajectory_edg_feedback_timeout").perform(context)
        )
        maximum_consecutive_starvations = int(
            LaunchConfiguration(
                "trajectory_maximum_consecutive_starvations"
            ).perform(context)
        )
    except ValueError as error:
        raise RuntimeError("JAKA servo 调度参数必须是数值") from error
    if not 1 <= maximum_servo_step_num <= 50:
        raise RuntimeError(
            "trajectory_maximum_servo_step_num 必须在 [1, 50] 内"
        )
    if maximum_servo_samples <= 0:
        raise RuntimeError("maximum_servo_samples 必须大于零")
    if (
        not math.isfinite(trajectory_goal_tolerance)
        or trajectory_goal_tolerance <= 0.0
    ):
        raise RuntimeError("trajectory_goal_tolerance 必须为有限正数")
    if (
        not math.isfinite(trajectory_start_tolerance)
        or trajectory_start_tolerance <= 0.0
    ):
        raise RuntimeError("trajectory_start_tolerance 必须为有限正数")
    if (
        not math.isfinite(trajectory_goal_timeout)
        or trajectory_goal_timeout <= 0.0
    ):
        raise RuntimeError("trajectory_goal_timeout 必须为有限正数")
    if (
        not math.isfinite(trajectory_feedback_period)
        or trajectory_feedback_period <= 0.0
    ):
        raise RuntimeError("trajectory_feedback_period 必须为有限正数")
    if (
        not math.isfinite(trajectory_status_period)
        or trajectory_status_period <= 0.0
    ):
        raise RuntimeError("trajectory_status_period 必须为有限正数")
    if (
        not math.isfinite(sdk_joint_velocity_period)
        or sdk_joint_velocity_period <= 0.0
    ):
        raise RuntimeError(
            "trajectory_sdk_joint_velocity_period 必须为有限正数"
        )
    if not math.isfinite(servo_filter_cutoff) or servo_filter_cutoff < 0.0:
        raise RuntimeError("trajectory_servo_filter_cutoff_hz 不能为负数")
    servo_filter_mode = LaunchConfiguration(
        "trajectory_servo_filter_mode"
    ).perform(context)
    if servo_filter_mode not in ("none", "joint_lpf", "joint_nlf", "foresight"):
        raise RuntimeError(
            "trajectory_servo_filter_mode 仅允许 none、joint_lpf、"
            "joint_nlf 或 foresight"
        )
    if servo_filter_mode == "joint_lpf" and servo_filter_cutoff <= 0.0:
        raise RuntimeError("joint_lpf 模式必须提供正数 cutoff frequency")
    nlf_limits = (
        servo_nlf_max_velocity,
        servo_nlf_max_acceleration,
        servo_nlf_max_jerk,
    )
    if any(not math.isfinite(value) for value in nlf_limits):
        raise RuntimeError("joint_nlf 的速度、加速度和 jerk 参数必须为有限数")
    if servo_filter_mode == "joint_nlf" and any(
        value <= 0.0 for value in nlf_limits
    ):
        raise RuntimeError("joint_nlf 模式必须显式提供正数速度、加速度和 jerk 上限")
    if not 3 <= servo_foresight_max_buffer <= 100:
        raise RuntimeError("trajectory_servo_foresight_max_buffer 必须在 [3, 100] 内")
    if not math.isfinite(servo_foresight_kp) or servo_foresight_kp <= 0.0:
        raise RuntimeError("trajectory_servo_foresight_kp 必须为有限正数")
    if (
        not math.isfinite(maximum_queue_starvation)
        or maximum_queue_starvation < 0.0
    ):
        raise RuntimeError("trajectory_maximum_queue_starvation 不能为负数")
    if not math.isfinite(edg_feedback_timeout) or edg_feedback_timeout < 0.024:
        raise RuntimeError("trajectory_edg_feedback_timeout 不能小于0.024秒")
    if maximum_consecutive_starvations < 0:
        raise RuntimeError(
            "trajectory_maximum_consecutive_starvations 不能为负数"
        )
    auto_home = LaunchConfiguration("auto_home").perform(context).lower() == "true"
    if auto_home:
        connect = LaunchConfiguration("connect").perform(context).lower() == "true"
        start_move_group = (
            LaunchConfiguration("start_move_group").perform(context).lower()
            == "true"
        )
        confirmed = (
            LaunchConfiguration("auto_home_confirmed").perform(context).lower()
            == "true"
        )
        if not connect or not start_move_group or not confirmed:
            raise RuntimeError(
                "auto_home:=true 要求 connect:=true、start_move_group:=true "
                "和 auto_home_confirmed:=true"
            )
        try:
            home_planning_attempts = int(
                LaunchConfiguration("home_planning_attempts").perform(context)
            )
            home_velocity_scale = float(
                LaunchConfiguration("home_velocity_scale").perform(context)
            )
            home_acceleration_scale = float(
                LaunchConfiguration("home_acceleration_scale").perform(context)
            )
            home_planning_timeout = float(
                LaunchConfiguration("home_planning_timeout").perform(context)
            )
            home_execution_timeout_margin = float(
                LaunchConfiguration(
                    "home_execution_timeout_margin"
                ).perform(context)
            )
            home_state_timeout = float(
                LaunchConfiguration("home_state_timeout").perform(context)
            )
            home_readiness_timeout = float(
                LaunchConfiguration("home_readiness_timeout").perform(context)
            )
            home_feedback_timeout = float(
                LaunchConfiguration("home_feedback_timeout").perform(context)
            )
            home_maximum_joint_travel = float(
                LaunchConfiguration(
                    "home_maximum_joint_travel"
                ).perform(context)
            )
            home_endpoint_tolerance = float(
                LaunchConfiguration("home_endpoint_tolerance").perform(context)
            )
        except ValueError as error:
            raise RuntimeError("自动回待机参数必须是数值") from error

        if not 1 <= home_planning_attempts <= 10:
            raise RuntimeError("home_planning_attempts 必须在 [1, 10] 内")
        if (
            not math.isfinite(home_velocity_scale)
            or not 0.0 < home_velocity_scale <= 1.0
        ):
            raise RuntimeError("home_velocity_scale 必须在 (0, 1] 内")
        if (
            not math.isfinite(home_acceleration_scale)
            or not 0.0 < home_acceleration_scale <= 1.0
        ):
            raise RuntimeError("home_acceleration_scale 必须在 (0, 1] 内")
        if (
            not math.isfinite(home_planning_timeout)
            or home_planning_timeout <= 0.0
        ):
            raise RuntimeError("home_planning_timeout 必须为有限正数")
        if (
            not math.isfinite(home_execution_timeout_margin)
            or home_execution_timeout_margin < 0.0
        ):
            raise RuntimeError("home_execution_timeout_margin 不能为负数")
        for name, value in (
            ("home_state_timeout", home_state_timeout),
            ("home_readiness_timeout", home_readiness_timeout),
            ("home_feedback_timeout", home_feedback_timeout),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise RuntimeError(f"{name} 必须为有限正数")
        if (
            not math.isfinite(home_maximum_joint_travel)
            or home_maximum_joint_travel <= 0.0
        ):
            raise RuntimeError("home_maximum_joint_travel 必须为有限正数")
        if (
            not math.isfinite(home_endpoint_tolerance)
            or home_endpoint_tolerance <= 0.0
            or home_endpoint_tolerance >= home_maximum_joint_travel
        ):
            raise RuntimeError(
                "home_endpoint_tolerance 必须为正数且小于最大关节行程"
            )
        if trajectory_goal_tolerance > home_endpoint_tolerance:
            raise RuntimeError(
                "trajectory_goal_tolerance 不能大于 "
                "home_endpoint_tolerance"
            )
        if trajectory_goal_timeout < home_execution_timeout_margin:
            raise RuntimeError(
                "trajectory_goal_timeout 不能小于 "
                "home_execution_timeout_margin，避免驱动内层提前中止"
            )
    return []


def generate_launch_description():
    bringup_share = get_package_share_directory("massage_bringup")
    description_share = get_package_share_directory("massage_description")
    robot_ip = LaunchConfiguration("robot_ip")
    connect = LaunchConfiguration("connect")
    auto_login = LaunchConfiguration("auto_login")
    start_move_group = LaunchConfiguration("start_move_group")
    use_rviz = LaunchConfiguration("use_rviz")
    auto_home = LaunchConfiguration("auto_home")

    robot_description = ParameterValue(
        Command([
            "xacro ",
            os.path.join(
                description_share,
                "urdf",
                "jaka_s5_massage.urdf.xacro",
            ),
            " use_rviz_sim:=false use_massage_head:=",
            LaunchConfiguration("use_massage_head"),
            " kinematic_model_file:=", LaunchConfiguration("kinematic_model_file"),
        ]),
        value_type=str,
    )
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )
    driver = Node(
        package="jaka_driver",
        executable="jaka_driver",
        name="jaka_driver",
        output="screen",
        parameters=[LaunchConfiguration("driver_parameters_file"), {
            "ip": robot_ip,
            "native_world_wrench_confirmed": ParameterValue(LaunchConfiguration("native_world_wrench_confirmed"),value_type=bool),
            "guarded_position_enabled": ParameterValue(LaunchConfiguration("guarded_position_enabled"), value_type=bool),
            "native_force_online_damping_enabled": ParameterValue(
                LaunchConfiguration("native_force_online_damping_enabled"), value_type=bool),
            "native_force_damping_request_max_age_s": ParameterValue(
                LaunchConfiguration("native_force_damping_request_max_age_s"), value_type=float),
            "native_force_damping_operation_timeout_s": ParameterValue(
                LaunchConfiguration("native_force_damping_operation_timeout_s"), value_type=float),
            "ft_frame_id": LaunchConfiguration("ft_frame_id"),
            "ft_data_type": LaunchConfiguration("ft_data_type"),
            "trajectory_host_timed_servo": ParameterValue(LaunchConfiguration("trajectory_host_timed_servo"), value_type=bool),
            "trajectory_use_edg": ParameterValue(LaunchConfiguration("trajectory_use_edg"), value_type=bool),
            "trajectory_edg_client_ip": ParameterValue(LaunchConfiguration("trajectory_edg_client_ip"), value_type=str),
            "trajectory_capture_dual_feedback": ParameterValue(LaunchConfiguration("trajectory_capture_dual_feedback"), value_type=bool),
            "trajectory_stream_feedback": ParameterValue(LaunchConfiguration("trajectory_stream_feedback"), value_type=bool),
            "trajectory_goal_tolerance": ParameterValue(
                LaunchConfiguration("trajectory_goal_tolerance"), value_type=float
            ),
            "trajectory_start_tolerance": ParameterValue(
                LaunchConfiguration("trajectory_start_tolerance"), value_type=float
            ),
            "trajectory_goal_timeout": ParameterValue(
                LaunchConfiguration("trajectory_goal_timeout"), value_type=float
            ),
            "trajectory_maximum_servo_step_num": ParameterValue(
                LaunchConfiguration("trajectory_maximum_servo_step_num"),
                value_type=int,
            ),
            "maximum_servo_samples": ParameterValue(
                LaunchConfiguration("maximum_servo_samples"), value_type=int
            ),
            "trajectory_feedback_period": ParameterValue(
                LaunchConfiguration("trajectory_feedback_period"), value_type=float
            ),
            "trajectory_status_period": ParameterValue(
                LaunchConfiguration("trajectory_status_period"), value_type=float
            ),
            "trajectory_capture_sdk_joint_velocity": ParameterValue(
                LaunchConfiguration("trajectory_capture_sdk_joint_velocity"),
                value_type=bool,
            ),
            "trajectory_sdk_joint_velocity_period": ParameterValue(
                LaunchConfiguration("trajectory_sdk_joint_velocity_period"),
                value_type=float,
            ),
            "trajectory_servo_filter_cutoff_hz": ParameterValue(
                LaunchConfiguration("trajectory_servo_filter_cutoff_hz"),
                value_type=float,
            ),
            "trajectory_servo_filter_mode": LaunchConfiguration(
                "trajectory_servo_filter_mode"
            ),
            "trajectory_servo_nlf_max_velocity_deg_s": ParameterValue(
                LaunchConfiguration("trajectory_servo_nlf_max_velocity_deg_s"),
                value_type=float,
            ),
            "trajectory_servo_nlf_max_acceleration_deg_s2": ParameterValue(
                LaunchConfiguration(
                    "trajectory_servo_nlf_max_acceleration_deg_s2"
                ),
                value_type=float,
            ),
            "trajectory_servo_nlf_max_jerk_deg_s3": ParameterValue(
                LaunchConfiguration("trajectory_servo_nlf_max_jerk_deg_s3"),
                value_type=float,
            ),
            "trajectory_servo_foresight_max_buffer": ParameterValue(
                LaunchConfiguration("trajectory_servo_foresight_max_buffer"),
                value_type=int,
            ),
            "trajectory_servo_foresight_kp": ParameterValue(
                LaunchConfiguration("trajectory_servo_foresight_kp"),
                value_type=float,
            ),
            "trajectory_error_code_file_path": LaunchConfiguration(
                "trajectory_error_code_file_path"
            ),
            "trajectory_maximum_queue_starvation": ParameterValue(
                LaunchConfiguration("trajectory_maximum_queue_starvation"),
                value_type=float,
            ),
            "trajectory_edg_feedback_timeout": ParameterValue(
                LaunchConfiguration("trajectory_edg_feedback_timeout"),
                value_type=float,
            ),
            "trajectory_maximum_consecutive_starvations": ParameterValue(
                LaunchConfiguration(
                    "trajectory_maximum_consecutive_starvations"
                ),
                value_type=int,
            ),
            "native_joint_move_progress_timeout": ParameterValue(
                LaunchConfiguration("native_joint_move_progress_timeout"),
                value_type=float,
            ),
            "native_joint_move_progress_epsilon": ParameterValue(
                LaunchConfiguration("native_joint_move_progress_epsilon"),
                value_type=float,
            ),
            "native_joint_move_endpoint_settle_timeout": ParameterValue(
                LaunchConfiguration("native_joint_move_endpoint_settle_timeout"),
                value_type=float,
            ),
            "native_joint_move_status_log_period": ParameterValue(
                LaunchConfiguration("native_joint_move_status_log_period"),
                value_type=float,
            ),
        }],
        condition=IfCondition(connect),
    )
    driver_login = Node(
        package="massage_bringup",
        executable="real_driver_login",
        output="screen",
        parameters=[{"jaka_service_timeout": 10.0}],
        condition=IfCondition(auto_login),
    )
    diagnostics = Node(
        package="massage_jaka",
        executable="hardware_readiness_node",
        output="screen",
        parameters=[{
            "world_frame": "world",
            "tool_frame": "massage_tool_tip",
            "trajectory_action":
                "/jaka_s5_controller/follow_joint_trajectory",
        }],
    )
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, "launch", "move_group_real.launch.py")
        ),
        condition=IfCondition(start_move_group),
        launch_arguments={
            "use_massage_head": LaunchConfiguration("use_massage_head"),
            "kinematic_model_file": LaunchConfiguration("kinematic_model_file"),
        }.items(),
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, "launch", "moveit_rviz_real.launch.py")
        ),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "use_massage_head": LaunchConfiguration("use_massage_head"),
            "kinematic_model_file": LaunchConfiguration("kinematic_model_file"),
        }.items(),
    )
    home_task = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, "launch", "return_home_real.launch.py")
        ),
        launch_arguments={
            "execute": "true",
            "parameters_confirmed": LaunchConfiguration("auto_home_confirmed"),
            "planning_attempts": LaunchConfiguration("home_planning_attempts"),
            "velocity_scale": LaunchConfiguration("home_velocity_scale"),
            "acceleration_scale": LaunchConfiguration(
                "home_acceleration_scale"
            ),
            "planning_timeout": LaunchConfiguration("home_planning_timeout"),
            "execution_timeout_margin": LaunchConfiguration(
                "home_execution_timeout_margin"
            ),
            "state_timeout": LaunchConfiguration("home_state_timeout"),
            "readiness_timeout": LaunchConfiguration("home_readiness_timeout"),
            "feedback_timeout": LaunchConfiguration("home_feedback_timeout"),
            "maximum_joint_travel": LaunchConfiguration(
                "home_maximum_joint_travel"
            ),
            "endpoint_tolerance": LaunchConfiguration(
                "home_endpoint_tolerance"
            ),
            "real_ptp_backend": LaunchConfiguration("real_ptp_backend"),
            "output_csv": LaunchConfiguration("home_output_csv"),
        }.items(),
        condition=IfCondition(auto_home),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_ip",
            default_value="",
            description="JAKA controller IP; no repository default is allowed",
        ),
        DeclareLaunchArgument("connect", default_value="false"),
        DeclareLaunchArgument("driver_parameters_file", default_value=os.path.join(
            get_package_share_directory("massage_bringup"), "config", "driver_feedback.yaml")),
        DeclareLaunchArgument("native_world_wrench_confirmed",default_value="false"),
        DeclareLaunchArgument("guarded_position_enabled", default_value="false"),
        DeclareLaunchArgument("native_force_online_damping_enabled", default_value="false"),
        DeclareLaunchArgument("native_force_damping_request_max_age_s", default_value="0.2"),
        DeclareLaunchArgument("native_force_damping_operation_timeout_s", default_value="0.2"),
        DeclareLaunchArgument("auto_login", default_value="false"),
        DeclareLaunchArgument("start_move_group", default_value="false"),
        DeclareLaunchArgument("use_massage_head", default_value="true"),
        DeclareLaunchArgument("kinematic_model_file", default_value=os.path.join(
            description_share, "urdf", "jaka_s5_controller.urdf")),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("auto_home", default_value="false"),
        DeclareLaunchArgument(
            "real_ptp_backend", default_value="native_joint_move"
        ),
        DeclareLaunchArgument("auto_home_confirmed", default_value="false"),
        DeclareLaunchArgument("home_planning_attempts", default_value="3"),
        DeclareLaunchArgument("home_velocity_scale", default_value="0.02"),
        DeclareLaunchArgument("home_acceleration_scale", default_value="0.02"),
        DeclareLaunchArgument("home_planning_timeout", default_value="5.0"),
        DeclareLaunchArgument(
            "home_execution_timeout_margin", default_value="15.0"
        ),
        DeclareLaunchArgument("home_state_timeout", default_value="30.0"),
        DeclareLaunchArgument("home_readiness_timeout", default_value="60.0"),
        DeclareLaunchArgument("home_feedback_timeout", default_value="1.0"),
        DeclareLaunchArgument("home_maximum_joint_travel", default_value="0.55"),
        DeclareLaunchArgument("home_endpoint_tolerance", default_value="0.002"),
        DeclareLaunchArgument("home_output_csv", default_value=""),
        DeclareLaunchArgument("ft_frame_id", default_value="Link_06"),
        DeclareLaunchArgument("ft_data_type", default_value="3"),
        DeclareLaunchArgument("trajectory_host_timed_servo", default_value="false"),
        DeclareLaunchArgument("trajectory_use_edg", default_value="false"),
        DeclareLaunchArgument("trajectory_edg_client_ip", default_value=""),
        DeclareLaunchArgument("trajectory_capture_dual_feedback", default_value="false"),
        DeclareLaunchArgument("trajectory_stream_feedback", default_value="false"),
        DeclareLaunchArgument("trajectory_goal_tolerance", default_value="0.002"),
        DeclareLaunchArgument("trajectory_start_tolerance", default_value="0.01"),
        DeclareLaunchArgument("trajectory_goal_timeout", default_value="15.0"),
        DeclareLaunchArgument(
            "trajectory_maximum_servo_step_num", default_value="50"
        ),
        DeclareLaunchArgument("maximum_servo_samples", default_value="50000"),
        DeclareLaunchArgument("trajectory_feedback_period", default_value="0.02"),
        DeclareLaunchArgument("trajectory_status_period", default_value="0.05"),
        DeclareLaunchArgument(
            "trajectory_capture_sdk_joint_velocity", default_value="false"
        ),
        DeclareLaunchArgument(
            "trajectory_sdk_joint_velocity_period", default_value="1.0"
        ),
        DeclareLaunchArgument(
            "trajectory_servo_filter_cutoff_hz", default_value="0.5"
        ),
        DeclareLaunchArgument(
            "trajectory_servo_filter_mode", default_value="joint_lpf"
        ),
        DeclareLaunchArgument(
            "trajectory_servo_nlf_max_velocity_deg_s", default_value="0.0"
        ),
        DeclareLaunchArgument(
            "trajectory_servo_nlf_max_acceleration_deg_s2", default_value="0.0"
        ),
        DeclareLaunchArgument(
            "trajectory_servo_nlf_max_jerk_deg_s3", default_value="0.0"
        ),
        DeclareLaunchArgument(
            "trajectory_servo_foresight_max_buffer", default_value="15"
        ),
        DeclareLaunchArgument(
            "trajectory_servo_foresight_kp", default_value="0.03"
        ),
        DeclareLaunchArgument(
            "trajectory_error_code_file_path", default_value=""
        ),
        DeclareLaunchArgument(
            "trajectory_maximum_queue_starvation", default_value="0.008"
        ),
        DeclareLaunchArgument(
            "trajectory_edg_feedback_timeout", default_value="0.024"
        ),
        DeclareLaunchArgument(
            "trajectory_maximum_consecutive_starvations", default_value="1"
        ),
        DeclareLaunchArgument(
            "native_joint_move_progress_timeout", default_value="10.0"
        ),
        DeclareLaunchArgument(
            "native_joint_move_progress_epsilon", default_value="0.00001"
        ),
        DeclareLaunchArgument(
            "native_joint_move_endpoint_settle_timeout", default_value="2.0"
        ),
        DeclareLaunchArgument(
            "native_joint_move_status_log_period", default_value="1.0"
        ),
        OpaqueFunction(function=_validate_arguments),
        LogInfo(
            msg=[
                "JAKA real bringup: connect=", connect,
                ", auto_login=", auto_login,
                ", auto_home=", auto_home,
                ". 本 launch 不会自动上电或使能。",
            ]
        ),
        robot_state_publisher,
        driver,
        driver_login,
        diagnostics,
        move_group,
        rviz,
        home_task,
    ])
