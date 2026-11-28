import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def launch_setup(context):
    use_head = LaunchConfiguration("use_massage_head").perform(context).lower()
    if use_head not in ("true", "false"):
        raise ValueError("use_massage_head 必须为 true 或 false")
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
        MoveItConfigsBuilder(
            "jaka_s5",
            package_name="jaka_s5_moveit_config",
        )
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

    generated_launch = generate_move_group_launch(moveit_config)
    return [SetParameter(name="use_sim_time", value=False), *generated_launch.entities]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_massage_head", default_value="true"),
        DeclareLaunchArgument("kinematic_model_file", default_value=os.path.join(
            get_package_share_directory("massage_description"), "urdf", "jaka_s5_controller.urdf")),
        DeclareLaunchArgument(
            "fastdds_profiles_file",
            default_value=os.environ.get(
                "FASTRTPS_DEFAULT_PROFILES_FILE",
                os.path.join(
                    get_package_share_directory("massage_bringup"),
                    "config", "moveit_fastdds.xml",
                ),
            ),
            description="Fast DDS profiles; preserves an existing operator profile",
        ),
        SetEnvironmentVariable(
            "FASTRTPS_DEFAULT_PROFILES_FILE",
            LaunchConfiguration("fastdds_profiles_file"),
        ),
        OpaqueFunction(function=launch_setup),
    ])
