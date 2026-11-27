"""Wrench-target base admittance; the arm must already be held externally."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def launch_setup(context):
    force_topic = LaunchConfiguration('force_topic').perform(context).strip()
    overrides = {
        'robot_namespace': ParameterValue(LaunchConfiguration('robot_namespace'), value_type=str),
        'action_name': ParameterValue(LaunchConfiguration('action_name'), value_type=str),
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
    }
    if force_topic:
        overrides['force_topic'] = force_topic
    node = LifecycleNode(
        package='sura_task_priority_actions', executable='net_pull_admittance_action_server',
        name='net_pull_admittance_action_server', namespace='', output='screen',
        parameters=[LaunchConfiguration('params_file'), overrides],
    )
    # Register both handlers before starting the node, avoiding startup-event races.
    configure = RegisterEventHandler(
        OnProcessStart(
            target_action=node,
            on_start=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=Transition.TRANSITION_CONFIGURE,
            ))],
        ), condition=IfCondition(LaunchConfiguration('autostart')),
    )
    activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=node, start_state='configuring', goal_state='inactive',
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=Transition.TRANSITION_ACTIVATE,
            ))],
        ), condition=IfCondition(LaunchConfiguration('autostart')),
    )
    return [configure, activate, node]


def generate_launch_description():
    share = get_package_share_directory('sura_task_priority_actions')
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='cirtesub'),
        DeclareLaunchArgument('action_name', default_value=''),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'net_pull_admittance.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('force_topic', default_value='',
                              description='Override the configured wrench input topic.'),
        OpaqueFunction(function=launch_setup),
    ])
