"""Runs ON THE RASPBERRY PI 3: the robot's own drivers.

    ros2 launch writer_hw robot.launch.py lidar_baud:=115200 ticks_per_rev:=374

robot_state_publisher (frames), base_bridge (Pico: motors, odometry, servo, gas),
sllidar_node (LiDAR -> /scan), gas_events, radio_tx (robot radio).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('writer_hw')
    xacro_file = os.path.join(pkg, 'urdf', 'writer_real.urdf.xacro')
    A = DeclareLaunchArgument
    LC = LaunchConfiguration

    def num(name):
        return ParameterValue(LC(name), value_type=float)

    args = [
        A('lidar_port', default_value='/dev/rplidar'),
        A('lidar_baud', default_value='115200', description='A1/A2M8: 115200, A2M12/A3/S1: 256000, C1: 460800'),
        A('lidar_z', default_value='0.21', description='ground to the LiDAR window centre (m), measure it'),
        A('pico_port', default_value='/dev/pico'),
        A('ticks_per_rev', default_value='374.0'),
        A('wheel_radius', default_value='0.0325'),
        A('wheel_separation', default_value='0.206'),
        A('max_wheel_speed', default_value='0.35'),
        A('gas', default_value='true'),
        A('mq7_alarm_raw', default_value='30000'),
        A('mq4_alarm_raw', default_value='30000'),
        A('radio', default_value='true'),
        A('radio_port', default_value='/dev/robot_radio'),
        A('key', default_value='demo'),
    ]
    robot_description = ParameterValue(Command(['xacro ', xacro_file, ' lidar_z:=', LC('lidar_z')]), value_type=str)

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}]),
        Node(package='writer_hw', executable='base_bridge', output='screen',
             parameters=[{'port': LC('pico_port'), 'ticks_per_rev': num('ticks_per_rev'),
                          'wheel_radius': num('wheel_radius'), 'wheel_separation': num('wheel_separation'),
                          'max_wheel_speed': num('max_wheel_speed')}]),
        Node(package='sllidar_ros2', executable='sllidar_node', name='sllidar_node', output='screen',
             parameters=[{'channel_type': 'serial', 'serial_port': LC('lidar_port'),
                          'serial_baudrate': ParameterValue(LC('lidar_baud'), value_type=int),
                          'frame_id': 'lidar_link', 'inverted': False, 'angle_compensate': True}]),
        Node(package='writer_hw', executable='gas_events', output='screen', condition=IfCondition(LC('gas')),
             parameters=[{'mq7_alarm_raw': ParameterValue(LC('mq7_alarm_raw'), value_type=int),
                          'mq4_alarm_raw': ParameterValue(LC('mq4_alarm_raw'), value_type=int)}]),
        Node(package='writer_hw', executable='radio_tx', output='screen', condition=IfCondition(LC('radio')),
             parameters=[{'port': LC('radio_port'), 'key': LC('key')}]),
    ]
    return LaunchDescription(args + nodes)
