"""Single real driver for finite Servo knead tests. Stop the old system first."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("trajectory_host_timed_servo", default_value="true"),
        DeclareLaunchArgument("trajectory_use_edg", default_value="false"),
        DeclareLaunchArgument("trajectory_edg_client_ip", default_value=""),
        DeclareLaunchArgument("trajectory_capture_dual_feedback", default_value="false"),
        DeclareLaunchArgument("trajectory_edg_feedback_timeout", default_value="0.024"),
        IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('massage_bringup'),'launch','real.launch.py')),
        launch_arguments={
            'robot_ip':'192.0.2.10','connect':'true','auto_login':'true','auto_home':'false',
            'start_move_group':'true','use_massage_head':'false','use_rviz':'true',
            'trajectory_host_timed_servo': LaunchConfiguration('trajectory_host_timed_servo'),
            'trajectory_use_edg': LaunchConfiguration('trajectory_use_edg'),
            'trajectory_edg_client_ip': LaunchConfiguration('trajectory_edg_client_ip'),
            'trajectory_capture_dual_feedback': LaunchConfiguration('trajectory_capture_dual_feedback'),
            'trajectory_edg_feedback_timeout': LaunchConfiguration('trajectory_edg_feedback_timeout'),
            'trajectory_stream_feedback':'true','trajectory_feedback_period':'0.05',
            'trajectory_servo_filter_mode':'none',
        }.items())])
