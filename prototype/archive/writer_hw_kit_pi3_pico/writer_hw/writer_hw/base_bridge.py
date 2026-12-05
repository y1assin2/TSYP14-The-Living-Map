#!/usr/bin/env python3
"""
base_bridge - Writer robot (real hardware): ROS 2 <-> Raspberry Pi Pico
=======================================================================
  /cmd_vel (geometry_msgs/Twist)  -> wheel speed targets -> Pico ("V l r")
  Pico encoder counts             -> /odom (nav_msgs/Odometry) + TF odom -> base_footprint
  /trapdoor_cmd (std_msgs/Float64, from beacon_drop_node) -> dispenser servo ("S deg")
  Pico gas readings               -> /writer/air (std_msgs/String, JSON) at 2 Hz

If no /cmd_vel arrives for `cmd_timeout` s it sends zero speeds; if this node dies,
the Pico stops the motors by itself after 0.5 s.

    ros2 run writer_hw base_bridge --ros-args -p ticks_per_rev:=374.0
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
from std_msgs.msg import Float64, String
from tf2_ros import TransformBroadcaster


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class BaseBridge(Node):
    def __init__(self):
        super().__init__('base_bridge')
        p = self.declare_parameter
        p('port', '/dev/pico')
        p('wheel_radius', 0.0325)        # m (measure: 1 m test in Part 6)
        p('wheel_separation', 0.206)     # m, centre of left tyre to centre of right tyre
        p('ticks_per_rev', 374.0)        # encoder ticks per WHEEL turn (measure: test 5.3)
        p('max_wheel_speed', 0.35)       # m/s, a wheel never goes faster
        p('cmd_timeout', 0.5)            # s without /cmd_vel -> stop
        p('odom_frame', 'odom')
        p('base_frame', 'base_footprint')
        p('publish_tf', True)            # false if robot_localization (EKF) publishes odom -> base
        p('odom_topic', '/odom')
        p('servo_rest_deg', 0.0)         # dispenser: pusher back
        p('servo_drop_deg', 180.0)       # dispenser: lowest beacon pushed out
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.r = float(g('wheel_radius'))
        self.L = float(g('wheel_separation'))
        self.tpr = float(g('ticks_per_rev'))
        self.vmax = float(g('max_wheel_speed'))
        self.timeout = float(g('cmd_timeout'))
        self.odom_frame, self.base_frame = str(g('odom_frame')), str(g('base_frame'))
        self.pub_tf = bool(g('publish_tf'))
        self.servo_rest, self.servo_drop = float(g('servo_rest_deg')), float(g('servo_drop_deg'))
        self.m_per_tick = 2.0 * math.pi * self.r / self.tpr

        self.ser = serial.Serial(str(g('port')), 115200, timeout=0.1)
        self.lock = threading.Lock()
        self._send('R 1')
        self._send('Z')

        self.odom_pub = self.create_publisher(Odometry, str(g('odom_topic')), 20)
        self.air_pub = self.create_publisher(String, '/writer/air', 5)
        self.tfb = TransformBroadcaster(self) if self.pub_tf else None
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Float64, '/trapdoor_cmd', self.on_trapdoor, 10)

        self.x = self.y = self.th = 0.0
        self.prev = None                 # (left, right, pico_ms)
        self.cmd = (0.0, 0.0)
        self.t_cmd = 0.0
        self.gas = (0, 0)
        self.t_gas = 0.0
        self.lines = 0
        self.create_timer(0.05, self.send_speeds)        # 20 Hz keep-alive to the Pico
        self.create_timer(5.0, self.health)
        threading.Thread(target=self.reader, daemon=True).start()
        self.get_logger().info(f'base_bridge on {g("port")}: r={self.r} m, L={self.L} m, '
                               f'{self.tpr:.0f} ticks/turn, max {self.vmax} m/s')

    # ---------------------------------------------------------------- to the Pico
    def _send(self, line):
        with self.lock:
            self.ser.write((line + '\n').encode())

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.t_cmd = time.monotonic()

    def send_speeds(self):
        v, w = self.cmd if time.monotonic() - self.t_cmd < self.timeout else (0.0, 0.0)
        vl, vr = v - w * self.L / 2.0, v + w * self.L / 2.0
        k = max(abs(vl), abs(vr)) / self.vmax
        if k > 1.0:                       # keep the turn radius, scale both wheels down
            vl, vr = vl / k, vr / k
        self._send(f'V {vl / self.m_per_tick:.1f} {vr / self.m_per_tick:.1f}')

    def on_trapdoor(self, msg):
        # beacon_drop_node: 0.0 = closed (rest), negative = open (drop)
        deg = self.servo_drop if msg.data < -0.3 else self.servo_rest
        self._send(f'S {deg:.0f}')

    # ---------------------------------------------------------------- from the Pico
    def reader(self):
        while rclpy.ok():
            try:
                raw = self.ser.readline()
            except serial.SerialException as e:
                self.get_logger().error(f'serial error: {e}')
                time.sleep(1.0)
                continue
            line = raw.decode(errors='ignore').strip()
            if not line:
                continue
            if line.startswith('E '):
                try:
                    _, l, r, g1, g2, ms = line.split()
                    self.on_counts(int(l), int(r), int(ms))
                    self.gas = (int(g1), int(g2))
                except ValueError:
                    pass
            elif line.startswith('ERR'):
                self.get_logger().warning(f'pico: {line}')

    def on_counts(self, cl, cr, ms):
        self.lines += 1
        if self.prev is None:
            self.prev = (cl, cr, ms)
            return
        pl, pr, pms = self.prev
        self.prev = (cl, cr, ms)
        dt = ((ms - pms) % (1 << 30)) / 1000.0
        if dt <= 0.0 or dt > 1.0:
            return
        dl, dr = (cl - pl) * self.m_per_tick, (cr - pr) * self.m_per_tick
        ds, dth = (dl + dr) / 2.0, (dr - dl) / self.L
        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
        now = self.get_clock().now().to_msg()
        q = yaw_to_quat(self.th)
        od = Odometry()
        od.header.stamp = now
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x, od.pose.pose.position.y = self.x, self.y
        (od.pose.pose.orientation.x, od.pose.pose.orientation.y,
         od.pose.pose.orientation.z, od.pose.pose.orientation.w) = q
        od.twist.twist.linear.x = ds / dt
        od.twist.twist.angular.z = dth / dt
        for i, c in ((0, 0.01), (7, 0.01), (14, 1e6), (21, 1e6), (28, 1e6), (35, 0.03)):
            od.pose.covariance[i] = c
        for i, c in ((0, 0.01), (7, 1e6), (14, 1e6), (21, 1e6), (28, 1e6), (35, 0.03)):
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
        tnow = time.monotonic()
        if tnow - self.t_gas >= 0.5:
            self.t_gas = tnow
            m = String()
            m.data = json.dumps({'mq7_raw': self.gas[0], 'mq4_raw': self.gas[1], 'stamp': time.time()})
            self.air_pub.publish(m)

    def health(self):
        if self.lines == 0:
            self.get_logger().warning('no data from the Pico for 5 s (cable? main.py running? R 0?)')
            self._send('R 1')
        self.lines = 0

    def destroy_node(self):
        try:
            self._send('V 0 0')
        except Exception:  # noqa: BLE001
            pass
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
