"""Runs ON THE LAPTOP (Ubuntu 26.04 + ROS 2 Lyrical, same Wi-Fi and ROS_DOMAIN_ID as the Pi 4).

    ros2 launch writer_hw laptop.launch.py explore:=false     # map by keyboard first
    ros2 launch writer_hw laptop.launch.py                    # autonomous exploration
    ros2 launch writer_hw laptop.launch.py drop:=true         # + beacon decisions (once the dropper is built)

slam_toolbox (map), frontier_explorer + beacon_drop_node (from the writer_robot
package, unchanged), beacon_record_node (signed LMB2 records for radio_tx).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def _record_node(context):
    if LaunchConfiguration('records').perform(context).lower() != 'true':
        return []
    path = os.path.expanduser(LaunchConfiguration('record_node').perform(context))
    if not os.path.isfile(path):
        return [LogInfo(msg=f'[laptop] beacon_record_node.py not found at {path}: no radio records')]
    args = ['python3', path, '--ros-args',
            '-p', 'key:=' + LaunchConfiguration('key').perform(context),
            '-p', 'anchor_lat:=' + LaunchConfiguration('anchor_lat').perform(context),
            '-p', 'anchor_lon:=' + LaunchConfiguration('anchor_lon').perform(context),
            '-p', 'map_yaw_deg:=' + LaunchConfiguration('map_yaw_deg').perform(context)]
    return [ExecuteProcess(cmd=args, output='screen')]


def generate_launch_description():
    pkg = get_package_share_directory('writer_hw')
    A, LC = DeclareLaunchArgument, LaunchConfiguration
    args = [
        A('explore', default_value='true'),
        A('drop', default_value='false', description='true once the beacon dropper is built'),
        A('magazine', default_value='5'),
        A('trail_gap', default_value='3.0', description='m between trail beacons (5 in the magazine!)'),
        A('records', default_value='false', description='true with the robot radio'),
        A('record_node', default_value='~/living_map/beacon_net/ros/beacon_record_node.py'),
        A('key', default_value='demo'),
        A('anchor_lat', default_value='36.8065'),
        A('anchor_lon', default_value='10.1815'),
        A('map_yaw_deg', default_value='0.0'),
    ]
    slam = LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                         namespace='', output='screen',
                         parameters=[os.path.join(pkg, 'config', 'slam_real.yaml')])
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                              transition_id=Transition.TRANSITION_ACTIVATE))]))
    configure = EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                            transition_id=Transition.TRANSITION_CONFIGURE))
    explorer = Node(package='writer_robot', executable='frontier_explorer', output='screen',
                    parameters=[os.path.join(pkg, 'config', 'explorer_real.yaml')],
                    condition=IfCondition(LC('explore')))
    drop = Node(package='writer_robot', executable='beacon_drop_node', output='screen',
                condition=IfCondition(LC('drop')),
                parameters=[{'use_sim_time': False, 'use_gz_spawn': False,
                             'magazine_capacity': ParameterValue(LC('magazine'), value_type=int),
                             'max_trail_gap_m': ParameterValue(LC('trail_gap'), value_type=float)}])
    return LaunchDescription(args + [
        slam, activate, configure,
        TimerAction(period=8.0, actions=[explorer]),       # let SLAM publish a first map
        drop,
        OpaqueFunction(function=_record_node),
    ])
