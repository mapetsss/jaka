"""Cabinet SDK owner + host ROS proxy. No login/power/enable helper is launched."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup = get_package_share_directory('massage_bringup')
    description = get_package_share_directory('massage_description')
    robot = ParameterValue(Command([
        'xacro ', os.path.join(description, 'urdf', 'jaka_s5_massage.urdf.xacro'),
        ' use_rviz_sim:=false use_massage_head:=true',
    ]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('cabinet_host', default_value='192.0.2.10'),
        DeclareLaunchArgument('cabinet_port', default_value='39001'),
        Node(package='jaka_driver', executable='cabinet_driver_proxy', output='screen',
             parameters=[{'cabinet_host': LaunchConfiguration('cabinet_host'),
                          'cabinet_port': ParameterValue(LaunchConfiguration('cabinet_port'), value_type=int)}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'move_group_real.launch.py')),
            launch_arguments={'use_massage_head': 'true'}.items()),
    ])
