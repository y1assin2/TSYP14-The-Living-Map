#!/usr/bin/env python3
"""
base_bridge - Writer robot (ENSIT 4WD, TT motors): ROS 2 <-> ESP32 base controller (v2)
=======================================================================================
  /cmd_vel (Twist)                -> side speed targets ("V l r") at 20 Hz
  ESP32 side counters + IMU yaw   -> /odom + TF odom -> base_footprint
  ESP32 IMU                       -> /imu/data_raw (sensor_msgs/Imu, frame imu_link)
  ESP32 ultrasonic                -> /ultrasonic/front (sensor_msgs/Range)
  ESP32 temperature / humidity    -> /environment/temperature, /environment/humidity,
                                     /writer/environment (JSON for env_events and the LCD)
  ESP32 battery divider           -> /battery (BatteryState)
  ESP32 gas (later)               -> /writer/air (JSON)
  everything, summarised          -> /writer/base_status (JSON, 2 Hz)
  /writer/lcd (String, lines separated by '\\n') -> the LCD on the ESP32 ("L0 ...")
  /writer/buzzer (UInt16, ms)     -> beep          /writer/headlight (Float32, %) -> headlight
  /trapdoor_cmd (Float64)         -> servo, for the beacon dropper later

ODOMETRY ON THIS ROBOT. The TT motors have no encoders, so the distance comes from the
commanded speed ("open loop", calibrated in Part 5) and, if wheel slot sensors are fitted,
from their counts. The HEADING comes from the IMU's gyro whenever the IMU works
(use_imu_heading): a skid-steer robot's wheels slide when it turns, the gyro does not.
"""
import json
import math
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, Range, RelativeHumidity, Temperature
from std_msgs.msg import Float32, Float64, String, UInt16
from tf2_ros import TransformBroadcaster

G = 9.80665
TEMP_SOURCES = {0: 'none', 1: 'AHT10/AHT20', 2: 'BME280', 3: 'BMP280', 4: 'DHT', 5: 'IMU chip'}


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class BaseBridge(Node):
    def __init__(self):
        super().__init__('base_bridge')
        p = self.declare_parameter
        p('port', '/dev/esp32')
        p('wheel_radius', 0.033)         # m, TT wheel 66 mm -> 0.033; corrected by the 1 m test
        p('wheel_separation', 0.25)      # m, EFFECTIVE (only used when the IMU is missing)
        p('ticks_per_rev', 1000.0)       # open loop: virtual ticks; slot sensors: 40 (20-slot disc)
        p('max_wheel_speed', 0.30)       # m/s
        p('cmd_timeout', 0.5)
        p('use_imu_heading', True)
        p('odom_frame', 'odom')
        p('base_frame', 'base_footprint')
        p('publish_tf', True)
        p('odom_topic', '/odom')
        p('us_frame', 'ultrasonic_link')
        p('imu_frame', 'imu_link')
        p('us_stop_mm', -1)              # >= 0: sent to the ESP32 at start
        p('battery_cells', 2)
        p('headlight_pct', 0.0)          # headlight brightness at start
        p('servo_rest_deg', 0.0)
        p('servo_drop_deg', 180.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.r = float(g('wheel_radius'))
        self.L = float(g('wheel_separation'))
        self.tpr = float(g('ticks_per_rev'))
        self.vmax = float(g('max_wheel_speed'))
        self.timeout = float(g('cmd_timeout'))
        self.use_imu = bool(g('use_imu_heading'))
        self.odom_frame, self.base_frame = str(g('odom_frame')), str(g('base_frame'))
        self.pub_tf = bool(g('publish_tf'))
        self.us_frame, self.imu_frame = str(g('us_frame')), str(g('imu_frame'))
        self.cells = int(g('battery_cells'))
        self.head = float(g('headlight_pct'))
        self.servo_rest, self.servo_drop = float(g('servo_rest_deg')), float(g('servo_drop_deg'))
        self.m_per_tick = 2.0 * math.pi * self.r / self.tpr
        self.port = str(g('port'))
        self.us_stop = int(g('us_stop_mm'))

        self.ser = None
        self.lock = threading.Lock()
        self.odom_pub = self.create_publisher(Odometry, str(g('odom_topic')), 20)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 20)
        self.air_pub = self.create_publisher(String, '/writer/air', 5)
        self.env_pub = self.create_publisher(String, '/writer/environment', 5)
        self.temp_pub = self.create_publisher(Temperature, '/environment/temperature', 5)
        self.hum_pub = self.create_publisher(RelativeHumidity, '/environment/humidity', 5)
        self.us_pub = self.create_publisher(Range, '/ultrasonic/front', 10)
        self.bat_pub = self.create_publisher(BatteryState, '/battery', 5)
        self.status_pub = self.create_publisher(String, '/writer/base_status', 5)
        self.tfb = TransformBroadcaster(self) if self.pub_tf else None
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Float64, '/trapdoor_cmd', self.on_trapdoor, 10)
        self.create_subscription(String, '/writer/lcd', self.on_lcd, 5)
        self.create_subscription(UInt16, '/writer/buzzer', lambda m: self._send(f'BZ {int(m.data)}'), 5)
        self.create_subscription(Float32, '/writer/headlight', lambda m: self._send(f'H {m.data:.0f}'), 5)

        self.x = self.y = self.th = 0.0
        self.v = self.w = 0.0
        self.prev = None                 # (left, right, esp_ms, yaw)
        self.cmd, self.t_cmd = (0.0, 0.0), 0.0
        self.gas = (0, 0)
        self.t_gas = 0.0
        self.us_mm, self.flags = -1, 0
        self.bat_mv = 0
        self.imu_yaw, self.t_imu, self.tilt = None, 0.0, 0.0
        self.env = {}
        self.lines = 0
        self.t_last_line = 0.0
        self.fw = ''
        self.lcd_sent = {}
        self.lcd_last = None
        self.create_timer(0.05, self.send_speeds)
        self.create_timer(0.5, self.publish_status)
        self.create_timer(5.0, self.health)
        threading.Thread(target=self.reader, daemon=True).start()
        self.get_logger().info(f'base_bridge on {self.port}: r={self.r} m, {self.tpr:.0f} ticks/turn, '
                               f'heading from {"IMU" if self.use_imu else "wheels"}, max {self.vmax} m/s')

    # ---------------------------------------------------------------- serial port
    def _open(self):
        try:
            s = serial.Serial(self.port, 115200, timeout=0.1)
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'cannot open {self.port}: {e} (retrying every 2 s)', throttle_duration_sec=10.0)
            return None
        self.get_logger().info(f'{self.port} open: the ESP32 restarts and measures the gyro - keep the robot STILL')
        time.sleep(3.0)                  # ESP32 reboot + 1.7 s gyro calibration
        s.reset_input_buffer()
        self.ser = s
        for cmd in ('R 1', 'Z', 'PING', 'STATUS'):
            self._send(cmd)
        if self.us_stop >= 0:
            self._send(f'U {self.us_stop}')
        if self.head > 0:
            self._send(f'H {self.head:.0f}')
        self.prev = None
        self.lcd_sent = {}
        if self.lcd_last is not None:           # the ESP32 restarted: show the last text again
            self._lcd_lines(self.lcd_last)
        return s

    def _send(self, line):
        s = self.ser
        if s is None:
            return
        try:
            with self.lock:
                s.write((line + '\n').encode())
        except (serial.SerialException, OSError):
            self.ser = None

    # ---------------------------------------------------------------- to the ESP32
    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.t_cmd = time.monotonic()

    def send_speeds(self):
        v, w = self.cmd if time.monotonic() - self.t_cmd < self.timeout else (0.0, 0.0)
        vl, vr = v - w * self.L / 2.0, v + w * self.L / 2.0
        k = max(abs(vl), abs(vr)) / self.vmax
        if k > 1.0:
            vl, vr = vl / k, vr / k
        self._send(f'V {vl / self.m_per_tick:.1f} {vr / self.m_per_tick:.1f}')

    def on_trapdoor(self, msg):
        self._send(f'S {self.servo_drop if msg.data < -0.3 else self.servo_rest:.0f}')

    def on_lcd(self, msg):
        self.lcd_last = msg.data
        self._lcd_lines(msg.data)

    def _lcd_lines(self, data):
        for i, text in enumerate(data.split('\n')[:4]):
            text = ''.join(ch if 32 <= ord(ch) < 127 else '?' for ch in text)[:20]
            if self.lcd_sent.get(i) != text:
                self._send(f'L{i} {text}')
                self.lcd_sent[i] = text

    # ---------------------------------------------------------------- from the ESP32
    def reader(self):
        while rclpy.ok():
            if self.ser is None:
                if self._open() is None:
                    time.sleep(2.0)
                continue
            try:
                raw = self.ser.readline()
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'serial error: {e} (cable unplugged?)')
                self.ser = None
                time.sleep(1.0)
                continue
            line = raw.decode(errors='ignore').strip()
            if not line:
                continue
            self.t_last_line = time.monotonic()
            f = line.split()
            try:
                if f[0] == 'E' and len(f) >= 8:
                    self.gas = (int(f[3]), int(f[4]))
                    self.us_mm, self.flags = int(f[6]), int(f[7])
                    self.on_counts(int(f[1]), int(f[2]), int(f[5]))
                elif f[0] == 'I' and len(f) == 10:
                    self.on_imu([int(x) for x in f[1:]])
                elif f[0] == 'T' and len(f) == 5:
                    self.on_temp(*[int(x) for x in f[1:]])
                elif f[0] == 'B' and len(f) == 2:
                    self.bat_mv = int(f[1])
                    self.publish_battery()
                elif line.startswith('OK PONG'):
                    self.fw = line[8:]
                    self.get_logger().info(f'ESP32 firmware: {self.fw}')
                elif line.startswith('ERR'):
                    self.get_logger().warning(f'esp32: {line}')
                elif line.startswith(('OK boot', 'OK STATUS')):
                    self.get_logger().info(f'esp32: {line}')
            except (ValueError, IndexError):
                pass

    def on_imu(self, v):
        yaw_mrad, _rate, tilt10, ax, ay, az, gx, gy, gz = v
        self.imu_yaw = yaw_mrad / 1000.0
        self.tilt = tilt10 / 10.0
        self.t_imu = time.monotonic()
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.imu_frame
        m.orientation_covariance[0] = -1.0              # no absolute orientation from a 6-axis IMU
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gx / 1000.0, gy / 1000.0, gz / 1000.0
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (
            ax / 1000.0 * G, ay / 1000.0 * G, az / 1000.0 * G)
        m.angular_velocity_covariance[0] = m.angular_velocity_covariance[4] = m.angular_velocity_covariance[8] = 0.0004
        m.linear_acceleration_covariance[0] = m.linear_acceleration_covariance[4] = 0.04
        m.linear_acceleration_covariance[8] = 0.04
        self.imu_pub.publish(m)

    def on_temp(self, t10, h10, p10, src):
        stamp = self.get_clock().now().to_msg()
        d = {'temp_c': None if t10 == -9999 else t10 / 10.0, 'humidity': None if h10 < 0 else h10 / 10.0,
             'pressure_hpa': None if p10 < 0 else p10 / 10.0, 'source': TEMP_SOURCES.get(src, '?'), 'stamp': time.time()}
        self.env = d
        m = String()
        m.data = json.dumps(d)
        self.env_pub.publish(m)
        if d['temp_c'] is not None:
            t = Temperature()
            t.header.stamp = stamp
            t.header.frame_id = 'base_link'
            t.temperature = d['temp_c']
            self.temp_pub.publish(t)
        if d['humidity'] is not None:
            h = RelativeHumidity()
            h.header.stamp = stamp
            h.header.frame_id = 'base_link'
            h.relative_humidity = d['humidity'] / 100.0
            self.hum_pub.publish(h)

    def imu_fresh(self):
        return self.use_imu and self.imu_yaw is not None and time.monotonic() - self.t_imu < 0.3

    def on_counts(self, cl, cr, ms):
        self.lines += 1
        yaw = self.imu_yaw if self.imu_fresh() else None
        if self.prev is None:
            self.prev = (cl, cr, ms, yaw)
            return
        pl, pr, pms, pyaw = self.prev
        self.prev = (cl, cr, ms, yaw)
        dt = ((ms - pms) % (1 << 32)) / 1000.0
        if dt <= 0.0 or dt > 1.0:
            return
        dl, dr = (cl - pl) * self.m_per_tick, (cr - pr) * self.m_per_tick
        ds = (dl + dr) / 2.0
        if yaw is not None and pyaw is not None:
            dth = yaw - pyaw                            # gyro: does not slide like the wheels
        else:
            dth = (dr - dl) / self.L
        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
        self.v, self.w = ds / dt, dth / dt
        now = self.get_clock().now().to_msg()
        q = yaw_to_quat(self.th)
        od = Odometry()
        od.header.stamp = now
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x, od.pose.pose.position.y = self.x, self.y
        (od.pose.pose.orientation.x, od.pose.pose.orientation.y,
         od.pose.pose.orientation.z, od.pose.pose.orientation.w) = q
        od.twist.twist.linear.x, od.twist.twist.angular.z = self.v, self.w
        open_loop = bool(self.flags & 12)
        lin = 0.08 if open_loop else 0.02
        ang = 0.02 if yaw is not None else 0.1
        for i, c in ((0, lin), (7, lin), (14, 1e6), (21, 1e6), (28, 1e6), (35, ang)):
            od.pose.covariance[i] = c
        for i, c in ((0, lin), (7, 1e6), (14, 1e6), (21, 1e6), (28, 1e6), (35, ang)):
            od.twist.covariance[i] = c
        self.odom_pub.publish(od)
        if self.tfb:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x, t.transform.translation.y = self.x, self.y
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            self.tfb.sendTransform(t)
        rg = Range()
        rg.header.stamp = now
        rg.header.frame_id = self.us_frame
        rg.radiation_type = Range.ULTRASOUND
        rg.field_of_view = 0.26
        rg.min_range, rg.max_range = 0.02, 4.0
        rg.range = math.inf if self.us_mm == 9999 else (math.nan if self.us_mm < 0 else self.us_mm / 1000.0)
        self.us_pub.publish(rg)
        tnow = time.monotonic()
        if tnow - self.t_gas >= 0.5:
            self.t_gas = tnow
            m = String()
            m.data = json.dumps({'mq7_raw': self.gas[0], 'mq4_raw': self.gas[1], 'stamp': time.time()})
            self.air_pub.publish(m)

    def battery_pct(self):
        if self.bat_mv <= 0 or self.cells <= 0:
            return None
        cell = self.bat_mv / 1000.0 / self.cells
        return round(max(0.0, min(1.0, (cell - 3.3) / (4.15 - 3.3))), 2)

    def publish_battery(self):
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.voltage = self.bat_mv / 1000.0 if self.bat_mv > 0 else math.nan
        pct = self.battery_pct()
        b.percentage = pct if pct is not None else math.nan
        b.present = self.bat_mv > 0
        self.bat_pub.publish(b)

    def publish_status(self):
        link = (time.monotonic() - self.t_last_line) < 1.0 and self.ser is not None
        st = {
            'link': link, 'fw': self.fw,
            'us_m': None if self.us_mm < 0 else (99.0 if self.us_mm == 9999 else self.us_mm / 1000.0),
            'us_stop': bool(self.flags & 1), 'watchdog': bool(self.flags & 2), 'open_loop': bool(self.flags & 12),
            'tilt_stop': bool(self.flags & 16), 'imu_ok': not (self.flags & 32), 'tilt_deg': self.tilt,
            'heading_from': 'imu' if self.imu_fresh() else 'wheels',
            'battery_v': self.bat_mv / 1000.0 if self.bat_mv > 0 else None, 'battery_pct': self.battery_pct(),
            'temp_c': self.env.get('temp_c'), 'humidity': self.env.get('humidity'),
            'x': round(self.x, 3), 'y': round(self.y, 3), 'yaw_deg': round(math.degrees(self.th), 1),
            'v': round(self.v, 3), 'w': round(self.w, 3),
        }
        m = String()
        m.data = json.dumps(st)
        self.status_pub.publish(m)

    def health(self):
        if self.ser is not None and self.lines == 0:
            self.get_logger().warning('no data from the ESP32 for 5 s (cable? firmware? R 0?)')
            self._send('R 1')
        if self.use_imu and self.lines and not self.imu_fresh():
            self.get_logger().warning('no IMU data: heading comes from the wheels (much less accurate)',
                                      throttle_duration_sec=30.0)
        self.lines = 0

    def destroy_node(self):
        self._send('V 0 0')
        super().destroy_node()


def main():
    rclpy.init()
    node = BaseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
