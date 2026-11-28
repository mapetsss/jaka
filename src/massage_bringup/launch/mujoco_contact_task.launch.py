"""One finite, headless six-axis pad-contact task, in its own checked ROS domain."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    task = Node(
        package='massage_mujoco', executable='mujoco_contact_task', output='screen',
        arguments=['--technique', LaunchConfiguration('technique'),
                   '--output', LaunchConfiguration('output_file')])
    return LaunchDescription([
        DeclareLaunchArgument('technique', default_value='press', choices=['press', 'push', 'knead']),
        DeclareLaunchArgument('output_file', description='New JSON evidence path; existing files are refused'),
        RegisterEventHandler(OnProcessExit(target_action=task, on_exit=[
            EmitEvent(event=Shutdown(reason='finite MuJoCo physical task exited'))])),
        task,
    ])
