from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os
import yaml


def preparation_node(context):
    path = LaunchConfiguration('profile').perform(context)
    with open(path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    # Project profiles belong to technique_task_real_node. Pass their parameters
    # explicitly so the differently named preparation node cannot ignore them.
    names = ('technique_task_real_node', '/technique_task_real_node',
             'force_control_session', '/force_control_session', '/**')
    entries = [document[name] for name in names if isinstance(document, dict) and name in document]
    if len(entries) != 1 or not isinstance(entries[0], dict):
        raise ValueError(f'{path}: expected one task, preparation, or wildcard ROS parameter block')
    parameters = entries[0].get('ros__parameters')
    if not isinstance(parameters, dict) or not isinstance(parameters.get('press_force'), dict):
        raise ValueError(f'{path}: press_force parameters are missing')
    return [Node(package='massage_task', executable='force_control_session_node', output='screen',
                 parameters=[parameters, {'target_normal_force': ParameterValue(
                     LaunchConfiguration('target_normal_force'), value_type=float)}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value=os.path.join(
            get_package_share_directory('massage_bringup'), 'config', 'press_force_profile.uniform_200ms_20261019.yaml')),
        DeclareLaunchArgument('target_normal_force', default_value='0.0'),
        OpaqueFunction(function=preparation_node),
    ])
