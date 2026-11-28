"""Three independent real-only module entries; no automatic contact preparation."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def _check_session(context):
    if LaunchConfiguration('task_session_id').perform(context):
        if LaunchConfiguration('start_real_system').perform(context).lower() != 'false':
            raise RuntimeError('managed task launch must keep start_real_system:=false')
    return []


def _task_exited(event, context):
    # Propagate a managed child's failure to its owning CLI. This launch contains
    # no driver/MoveGroup in managed mode; legacy system launch behavior is unchanged.
    if LaunchConfiguration('task_session_id').perform(context) and event.returncode != 0:
        raise RuntimeError(f'managed task node failed with exit code {event.returncode}')
    return []


def generate_launch_description():
    bringup=get_package_share_directory('massage_bringup')
    description=get_package_share_directory('massage_description')
    model=(MoveItConfigsBuilder('jaka_s5',package_name='jaka_s5_moveit_config')
        .robot_description(file_path=os.path.join(description,'urdf','jaka_s5_massage.urdf.xacro'),
            mappings={'use_rviz_sim':'false','use_massage_head':'true',
                'initial_positions_file':os.path.join(description,'config','initial_positions_massage_standby.yaml')})
        .robot_description_semantic(file_path=os.path.join(description,'config','jaka_s5_massage.srdf'))
        .joint_limits(file_path='config/joint_limits_real.yaml').to_moveit_configs())
    def start_system(context):
        if LaunchConfiguration('start_real_system').perform(context).lower() != 'true':
            return []
        cabinet = LaunchConfiguration('execution_location').perform(context) == 'cabinet'
        name = 'cabinet_system.launch.py' if cabinet else 'real_ptp_system.launch.py'
        arguments = {'cabinet_host': LaunchConfiguration('cabinet_host'),
                     'cabinet_port': LaunchConfiguration('cabinet_port')} if cabinet else {
                         'use_massage_head': 'true',
                         'driver_parameters_file': LaunchConfiguration('device_parameters_file')}
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', name)), launch_arguments=arguments.items())]
    system = OpaqueFunction(function=start_system)
    task = Node(package='massage_task', executable='real_technique_modules_node', output='screen',
        parameters=[model.to_dict(), model.robot_description_kinematics,
            LaunchConfiguration('device_parameters_file'),
            {'execution_location': ParameterValue(LaunchConfiguration('execution_location'), value_type=str),
             'task_session_id': ParameterValue(LaunchConfiguration('task_session_id'), value_type=str),
             'task_endpoint': ParameterValue(LaunchConfiguration('task_endpoint'), value_type=str)}])
    return LaunchDescription([
        DeclareLaunchArgument('execution_location', default_value='cabinet'),
        DeclareLaunchArgument('cabinet_host', default_value='192.0.2.10'),
        DeclareLaunchArgument('cabinet_port', default_value='39001'),
        DeclareLaunchArgument('start_real_system',default_value='false',description='Start only when the unique real driver/MoveGroup is absent'),
        DeclareLaunchArgument('device_parameters_file',default_value=os.environ.get(
            'JAKA_TASK_DEVICE_PARAMETERS_FILE', os.path.join(bringup,'config','driver_feedback.yaml')),
            description='Existing driver/health configuration; task speed and acceleration derive from path and time'),
        DeclareLaunchArgument('task_session_id', default_value='', description='Owning CLI Goal UUID'),
        DeclareLaunchArgument('task_endpoint', default_value='', description='One admitted module endpoint'),
        OpaqueFunction(function=_check_session),
        RegisterEventHandler(OnProcessExit(target_action=task, on_exit=_task_exited)),
        system,
        task,
    ])
