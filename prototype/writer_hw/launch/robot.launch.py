"""Runs ON THE RASPBERRY PI 4 of the ENSIT robot (v3: TT motors, IMU, temperature, LCD on the ESP32).

    ~/start_robot.sh          (Part 7: this launch with your measured values)

robot_state_publisher (frames), base_bridge (ESP32: motors, open-loop odometry + IMU heading,
ultrasonic, temperature, battery, LCD text), ydlidar_ros2_driver_node (/scan, YDLIDAR; model with lidar_model:=X2/X4/Tmini...), v4l2_camera
(/camera/image_raw), vision_event_detector (colour hazards), status_lcd (what the LCD says),
env_events (heat events; gas later), radio_tx (later).
Switch a part off with camera:=false vision:=false lcd:=false events:=false ...
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DIMS = ['body_l', 'body_w', 'body_h', 'body_z', 'track', 'wheelbase', 'lidar_x', 'lidar_z', 'lidar_yaw',
        'cam_x', 'cam_z', 'cam_pitch', 'us_x', 'us_z', 'imu_x', 'imu_z']


def _camera(context):
    LC = LaunchConfiguration
    if LC('camera').perform(context).lower() != 'true':
        return []
    w, h, fps = (int(LC(n).perform(context)) for n in ('cam_width', 'cam_height', 'cam_fps'))
    return [Node(package='v4l2_camera', executable='v4l2_camera_node', name='webcam', output='screen',
                 parameters=[{'video_device': LC('camera_device').perform(context),
                              'image_size': [w, h], 'time_per_frame': [1, fps],
                              'pixel_format': LC('cam_format').perform(context), 'output_encoding': 'rgb8',
                              'camera_frame_id': 'camera_link_optical'}],
                 remappings=[('image_raw', '/camera/image_raw'), ('camera_info', '/camera/camera_info')])]


def _lidar(context):
    """YDLIDAR: settings from ydlidar_ros2_driver/params/<lidar_model>.yaml, our port and frame on top."""
    LC = LaunchConfiguration
    model = LC('lidar_model').perform(context).strip()
    share = get_package_share_directory('ydlidar_ros2_driver')
    folder = os.path.join(share, 'params')
    yaml = os.path.join(folder, model + '.yaml')
    if not os.path.isfile(yaml):
        known = sorted(f[:-5] for f in os.listdir(folder) if f.endswith('.yaml'))
        raise RuntimeError(f'lidar_model:={model} unknown. Use one of: {", ".join(known)}')
    over = {'port': LC('lidar_port').perform(context), 'frame_id': 'lidar_link'}
    baud = LC('lidar_baud').perform(context).strip()
    if baud not in ('', '0'):
        over['baudrate'] = int(baud)
    # scan orientation: reversion = turn the scan 180 deg, inverted = mirror it (empty = the model file's value)
    for arg, key in (('lidar_reversion', 'reversion'), ('lidar_inverted', 'inverted')):
        v = LC(arg).perform(context).strip().lower()
        if v in ('true', 'false'):
            over[key] = (v == 'true')
    return [Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
                 name='ydlidar_ros2_driver_node', output='screen', parameters=[yaml, over])]


def generate_launch_description():
    pkg = get_package_share_directory('writer_hw')
    xacro_file = os.path.join(pkg, 'urdf', 'writer_real.urdf.xacro')
    A, LC = DeclareLaunchArgument, LaunchConfiguration

    def num(name):
        return ParameterValue(LC(name), value_type=float)

    def integer(name):
        return ParameterValue(LC(name), value_type=int)

    def boolean(name):
        return ParameterValue(LC(name), value_type=bool)

    args = [
        A('esp32_port', default_value='/dev/esp32'),
        A('lidar_port', default_value='/dev/lidar'),
        A('lidar_model', default_value='X2',
          description='YDLIDAR model = a file in ydlidar_ros2_driver/params: X2, X3, X4, X4-Pro, Tmini, G2, G4 ...'),
        A('lidar_baud', default_value='0', description='0 = the baud rate of the model file'),
        A('lidar_reversion', default_value='', description='true/false: turn the scan 180 deg (empty = model file)'),
        A('lidar_inverted', default_value='', description='true/false: mirror the scan (empty = model file)'),
        A('camera_device', default_value='/dev/webcam'),
        # odometry (Part 5 test 5 and Part 7)
        A('ticks_per_rev', default_value='1000.0', description='1000 without wheel sensors, 40 with 20-slot discs'),
        A('wheel_radius', default_value='0.033'),
        A('wheel_separation', default_value='0.25', description='only used if the IMU is missing'),
        A('max_wheel_speed', default_value='0.30'),
        A('use_imu_heading', default_value='true'),
        A('us_stop_mm', default_value='-1', description='-1 = keep the value saved in the ESP32'),
        A('battery_cells', default_value='2'),
        A('headlight', default_value='0', description='headlight brightness at start, %'),
        # robot dimensions (Part 1.4), metres
        A('body_l', default_value='0.25'), A('body_w', default_value='0.15'), A('body_h', default_value='0.06'),
        A('body_z', default_value='0.03'), A('track', default_value='0.17'), A('wheelbase', default_value='0.15'),
        A('lidar_x', default_value='0.0'), A('lidar_z', default_value='0.16'), A('lidar_yaw', default_value='0.0'),
        A('cam_x', default_value='0.12'), A('cam_z', default_value='0.12'), A('cam_pitch', default_value='0.0'),
        A('us_x', default_value='0.13'), A('us_z', default_value='0.05'),
        A('imu_x', default_value='0.0'), A('imu_z', default_value='0.08'),
        # webcam + vision
        A('camera', default_value='true'),
        A('cam_width', default_value='640'), A('cam_height', default_value='480'), A('cam_fps', default_value='15'),
        A('cam_format', default_value='YUYV'),
        A('vision', default_value='true'),
        A('hfov_rad', default_value='1.05'),
        A('vision_min_area', default_value='800'),
        A('hazard_width', default_value='0.30'),
        # LCD (wired to the ESP32)
        A('lcd', default_value='true'),
        A('lcd_cols', default_value='16'), A('lcd_rows', default_value='2'),
        # heat / gas events
        A('events', default_value='true'),
        A('temp_alarm_c', default_value='45.0'),
        A('gas', default_value='false'),
        A('mq7_alarm_raw', default_value='30000'), A('mq4_alarm_raw', default_value='30000'),
        # robot radio (later)
        A('radio', default_value='false'),
        A('radio_port', default_value='/dev/robot_radio'),
        A('key', default_value='demo'),
    ]
    xacro_cmd = ['xacro ', xacro_file, ' wheel_r:=', LC('wheel_radius')]
    for d in DIMS:
        xacro_cmd += [f' {d}:=', LC(d)]
    robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}]),
        Node(package='writer_hw', executable='base_bridge', output='screen',
             parameters=[{'port': LC('esp32_port'), 'ticks_per_rev': num('ticks_per_rev'),
                          'wheel_radius': num('wheel_radius'), 'wheel_separation': num('wheel_separation'),
                          'max_wheel_speed': num('max_wheel_speed'), 'use_imu_heading': boolean('use_imu_heading'),
                          'us_stop_mm': integer('us_stop_mm'), 'battery_cells': integer('battery_cells'),
                          'headlight_pct': num('headlight')}]),
        OpaqueFunction(function=_lidar),
        OpaqueFunction(function=_camera),
        Node(package='writer_robot', executable='vision_event_detector', output='screen',
             condition=IfCondition(LC('vision')),
             parameters=[{'use_sim_time': False, 'hfov_rad': num('hfov_rad'),
                          'camera_offset_m': num('cam_x'), 'camera_height_m': num('cam_z'),
                          'min_area_px': num('vision_min_area'), 'hazard_width_m': num('hazard_width')}]),
        Node(package='writer_hw', executable='status_lcd', output='screen', condition=IfCondition(LC('lcd')),
             parameters=[{'cols': integer('lcd_cols'), 'rows': integer('lcd_rows'),
                          'battery_cells': integer('battery_cells')}]),
        Node(package='writer_hw', executable='env_events', output='screen', condition=IfCondition(LC('events')),
             parameters=[{'temp_alarm_c': num('temp_alarm_c'), 'gas': boolean('gas'),
                          'mq7_alarm_raw': integer('mq7_alarm_raw'), 'mq4_alarm_raw': integer('mq4_alarm_raw')}]),
        Node(package='writer_hw', executable='radio_tx', output='screen', condition=IfCondition(LC('radio')),
             parameters=[{'port': LC('radio_port'), 'key': LC('key')}]),
    ]
    return LaunchDescription(args + nodes)
