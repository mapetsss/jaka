"""Finite continuous joint trajectory; existing SDK action on real, FJT on MuJoCo."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def setup(context):
    def value(name): return LaunchConfiguration(name).perform(context)
    backend = value('backend')
    if backend not in ('real', 'mujoco'): raise RuntimeError('backend must be real or mujoco')
    def boolean(name):
        text=value(name).lower()
        if text not in ('true','false'): raise RuntimeError(name+' must be true/false')
        return text=='true'
    execute=boolean('execute')
    confirmed=boolean('real_execution_confirmed')
    if backend=='real' and execute and not confirmed: raise RuntimeError('real_execution_confirmed:=true required')
    share=get_package_share_directory('massage_description')
    model=(MoveItConfigsBuilder('jaka_s5',package_name='jaka_s5_moveit_config')
        .robot_description(file_path=os.path.join(share,'urdf/jaka_s5_massage.urdf.xacro'),mappings={'use_rviz_sim':'false','use_massage_head':'false' if backend=='real' else 'true'})
        .robot_description_semantic(file_path=os.path.join(share,'config/jaka_s5_massage.srdf'))
        .joint_limits(file_path='config/joint_limits_'+('real' if backend=='real' else 'sim')+'.yaml').to_moveit_configs())
    params={name:float(value(name)) for name in ('source_period','rpm','diameter_mm','ramp_seconds','rapid_rate','center_x','center_y','center_z')}
    params.update(backend=backend,execute=execute,real_execution_confirmed=confirmed,use_sim_time=backend=='mujoco',cycles=int(value('cycles')),native_ptp_max_speed=float(value('travel_speed')),native_ptp_max_acceleration=float(value('travel_acceleration')),tracking_limit_mm=10.0,output_directory=value('output_directory'))
    return [Node(package='massage_bringup',executable='knead_servo_demo',output='screen',parameters=[model.to_dict(),params])]


def generate_launch_description():
    defaults=dict(source_period='0.016',backend='mujoco',execute='false',real_execution_confirmed='false',rpm='2.0',diameter_mm='100.0',cycles='1',ramp_seconds='3.0',travel_speed='0.25',travel_acceleration='0.12',rapid_rate='0.5',center_x='-0.471238630147741',center_y='0.156275068796867',center_z='0.281381721182422',output_directory='/tmp/knead_servo')
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=setup)])
