import os
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _launch_setup(context):
    description_share = get_package_share_directory('massage_description')
    initial_file = LaunchConfiguration('initial_positions_file').perform(context)
    with open(initial_file, encoding='utf-8') as stream:
        positions = yaml.safe_load(stream)['initial_positions']
    config = (
        MoveItConfigsBuilder('jaka_s5', package_name='jaka_s5_moveit_config')
        .robot_description(
            file_path=os.path.join(description_share, 'urdf', 'jaka_s5_massage.urdf.xacro'),
            mappings={'use_rviz_sim': 'true',
                      'use_massage_head': 'true', 'initial_positions_file': initial_file})
        .robot_description_semantic(
            file_path=os.path.join(description_share, 'config', 'jaka_s5_massage.srdf'))
        .joint_limits(file_path='config/joint_limits_sim.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
    # Include the fixed tool chain in IK and RViz's end-effector target.
    semantic = ET.fromstring(config.robot_description_semantic['robot_description_semantic'])
    group = semantic.find("group[@name='jaka_s5']")
    for child in list(group):
        group.remove(child)
    ET.SubElement(group, 'chain', base_link='Link_00', tip_link='massage_tool_tip')
    work = ET.SubElement(semantic, 'group_state', name='work', group='jaka_s5')
    for index in range(1, 7):
        name = f'joint_{index}'
        ET.SubElement(work, 'joint', name=name, value=str(float(positions[name])))
    config.robot_description_semantic['robot_description_semantic'] = ET.tostring(semantic, encoding='unicode')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[config.robot_description], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[config.robot_description,
                         os.path.join(get_package_share_directory('massage_bringup'),
                                      'config', 'massage_tool_mock_controllers.yaml')], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'jaka_s5_controller'], output='screen'),
        Node(package='moveit_ros_move_group', executable='move_group',
             parameters=[config.to_dict(), {
                 'use_sim_time': False,
                 'publish_robot_description_semantic': True,
                 'publish_planning_scene': True,
                 'publish_geometry_updates': True,
                 'publish_state_updates': True,
                 'publish_transforms_updates': True,
             }], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[config.robot_description, config.robot_description_semantic,
                         config.robot_description_kinematics, config.planning_pipelines,
                         config.joint_limits, {'use_sim_time': False}],
             condition=IfCondition(LaunchConfiguration('use_rviz')), output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('initial_positions_file', default_value=os.path.join(
            get_package_share_directory('massage_description'), 'config',
            'initial_positions_massage_work.yaml')),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(
            get_package_share_directory('massage_bringup'), 'config', 'massage_tool_model.rviz')),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])
