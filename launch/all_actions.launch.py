"""Start all task-priority action servers with their own lifecycle handlers."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('sura_task_priority_actions')
    actions = [
        DeclareLaunchArgument('robot_namespace', default_value='cirtesub'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
    ]
    for name in ('grasp', 'gripper', 'pull_net', 'net_pull_admittance', 'estimate_net_wrench'):
        actions.extend([
            DeclareLaunchArgument(
                f'{name}_params_file',
                default_value=os.path.join(share, 'config', f'{name}.yaml')),
            DeclareLaunchArgument(f'{name}_action_name', default_value=''),
        ])

    for name in ('grasp', 'gripper', 'pull_net', 'net_pull_admittance', 'estimate_net_wrench'):
        # Child launches use the same generic argument names. Keep each include
        # scoped so its params_file/action_name cannot leak into another server.
        actions.append(GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, 'launch', f'{name}.launch.py')),
                launch_arguments={
                    'robot_namespace': LaunchConfiguration('robot_namespace'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'autostart': LaunchConfiguration('autostart'),
                    'params_file': LaunchConfiguration(f'{name}_params_file'),
                    'action_name': LaunchConfiguration(f'{name}_action_name'),
                }.items(),
            ),
        ]))
    return LaunchDescription(actions)
