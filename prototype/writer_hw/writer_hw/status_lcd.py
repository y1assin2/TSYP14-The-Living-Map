#!/usr/bin/env python3
"""
status_lcd - Writer robot: composes the robot status for the LCD (v2)
=====================================================================
The LCD is wired to the ESP32, not to the Pi: this node only writes text on
/writer/lcd (lines separated by '\n'); base_bridge sends it to the ESP32.
  16x2:  line 1  state + battery            "EXPLORE     7.9V"
         line 2  an alert, or in turn:      "US 0.42 LIDAR ok" / "T 24.5C H 41%" /
                                            "Beacons 2 GAS" / "192.168.43.57"
  20x4:  line 1  state + battery            "EXPLORE        7.9V"
         line 2  ultrasonic + temperature   "US 0.42m  T 24.5C"
         line 3  beacons + last event       "Beacons 2  Ev GAS"
         line 4  an alert, or the IP        "IP 192.168.43.57"
Alerts, most important first: NO ESP32 LINK, TILTED, BATTERY LOW, US STOP, NO LIDAR,
NO IMU, WATCHDOG.

Reads: /writer/base_status (base_bridge), /writer/explorer_status (frontier_explorer),
/writer/beacon_dropped, /writer/events, /scan.

    ros2 run writer_hw status_lcd --ros-args -p cols:=20 -p rows:=4
"""
import json
import socket
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String



def ip_address():
    """The Pi's address on the Wi-Fi (what you type after ssh robot@...)."""
    try:
        out = subprocess.run(['hostname', '-I'], capture_output=True, text=True, timeout=1.0).stdout.split()
        for a in out:
            if '.' in a and not a.startswith('127.') and not a.startswith('172.17.'):
                return a
    except (OSError, subprocess.SubprocessError):
        pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))
        a = s.getsockname()[0]
        s.close()
        return a
    except OSError:
        return 'no network'


class StatusLcd(Node):
    def __init__(self):
        super().__init__('status_lcd')
        p = self.declare_parameter
        p('cols', 16)
        p('rows', 2)
        p('cell_low_v', 3.45)          # per cell, under load
        p('battery_cells', 2)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cols, self.rows = int(g('cols')), int(g('rows'))
        self.cell_low = float(g('cell_low_v'))
        self.cells = int(g('battery_cells'))
        self.lcd_pub = self.create_publisher(String, '/writer/lcd', 5)
        self.shown = None
        self.base = {}
        self.t_base = 0.0
        self.state = ''
        self.t_state = 0.0
        self.beacons = 0
        self.last_event = ''
        self.t_scan = 0.0
        self.ip = ip_address()
        self.t_ip = time.monotonic()
        self.page = 0
        self.t_page = time.monotonic()

        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/writer/base_status', self.on_base, 5)
        self.create_subscription(String, '/writer/explorer_status', self.on_state, 5)
        self.create_subscription(String, '/writer/beacon_dropped', self.on_beacon, latched)
        self.create_subscription(String, '/writer/events', self.on_event, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.5, self.draw)
        self.show(['Living Map', self.ip, 'robot launch', 'started'])

    # ---------------------------------------------------------------- inputs
    def on_base(self, msg):
        try:
            self.base = json.loads(msg.data)
            self.t_base = time.monotonic()
        except ValueError:
            pass

    def on_state(self, msg):
        self.state = msg.data.split(':', 1)[0].strip().upper()
        self.t_state = time.monotonic()

    def on_beacon(self, _msg):
        self.beacons += 1

    def on_event(self, msg):
        try:
            d = json.loads(msg.data)
            self.last_event = str(d.get('event_type') or d.get('type') or '?').upper()
        except ValueError:
            self.last_event = msg.data[:8].upper()

    def on_scan(self, _msg):
        self.t_scan = time.monotonic()

    # ---------------------------------------------------------------- screen
    def show(self, lines):
        lines = [str(t)[:self.cols] for t in lines[:self.rows]]
        if lines != self.shown:
            m = String()
            m.data = '\n'.join(lines)
            self.lcd_pub.publish(m)
            self.shown = lines

    def alert(self, now):
        b = self.base
        if now - self.t_base > 2.0 or not b.get('link'):
            return 'NO ESP32 LINK'
        if b.get('tilt_stop'):
            return f'TILTED {b.get("tilt_deg", 0):.0f}deg STOP'
        v = b.get('battery_v')
        if v and self.cells > 0 and v / self.cells < self.cell_low:
            return f'BATTERY LOW {v:.1f}V'
        if b.get('us_stop'):
            us = b.get('us_m')
            return f'US STOP {us:.2f}m' if us is not None else 'US STOP'
        if now - self.t_scan > 2.0:
            return 'NO LIDAR'
        if not b.get('imu_ok', True):
            return 'NO IMU'
        if b.get('watchdog') and now - self.t_state < 3.0:
            return 'WATCHDOG STOP'
        return ''

    def draw(self):
        now = time.monotonic()
        if now - self.t_ip > 10.0:
            self.ip, self.t_ip = ip_address(), now
        b = self.base
        state = self.state if now - self.t_state < 3.0 else ('READY' if b.get('link') else 'NO LINK')
        v = b.get('battery_v')
        bat = f'{v:.1f}V' if v else '--.-V'
        us = b.get('us_m')
        us_txt = '--' if us is None else ('>4m' if us >= 99 else f'{us:.2f}')
        lidar = 'ok' if now - self.t_scan < 2.0 else '--'
        t = b.get('temp_c')
        h = b.get('humidity')
        t_txt = '--' if t is None else f'{t:.1f}C'
        env_txt = f'T {t_txt}' + ('' if h is None else f' H {h:.0f}%')
        ev = self.last_event[:7] if self.last_event else '-'
        alert = self.alert(now)
        if self.rows >= 4 and self.cols >= 20:
            self.show([state[:self.cols - 7].ljust(self.cols - 6) + bat.rjust(6),
                       f'US {us_txt}m  T {t_txt}',
                       f'Beacons {self.beacons}  Ev {ev}',
                       ('!' + alert) if alert else f'IP {self.ip}'])
        else:
            l1 = state[:self.cols - 7].ljust(self.cols - 6) + bat.rjust(6)
            if alert:
                l2 = '!' + alert
            else:
                if now - self.t_page > 3.0:
                    self.page, self.t_page = (self.page + 1) % 4, now
                l2 = [f'US {us_txt} LIDAR {lidar}', env_txt, f'Beacons {self.beacons} {ev}', self.ip][self.page]
            self.show([l1, l2])

    def destroy_node(self):
        self.show(['Living Map', 'ROS stopped', '', ''])
        super().destroy_node()

def main():
    rclpy.init()
    node = StatusLcd()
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
