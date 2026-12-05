#!/usr/bin/env python3
"""
gas_events - Writer robot (real hardware): MQ gas readings -> mine GAS events
=============================================================================
Reads /writer/air (from base_bridge) and, when a sensor crosses its alarm level,
publishes the same messages as the simulation's mine_sensors node:
  /writer/events  (JSON, event_type "gas")  -> beacon_drop_node drops a GAS beacon
  /writer/hazard  (JSON, type "gas")        -> the explorer keeps away (keep-out disc)

Alarm levels are RAW ADC numbers (0..65535): read the clean-air value in test 5.5,
then set the alarm well above it (for example clean + 8000).
One event per gas source: the sensor must fall back under 80 % of the alarm
level and the robot must move `rearm_dist_m` before the same gas fires again.
"""
import json
import math
import time

import rclpy
import tf2_ros
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class GasEvents(Node):
    def __init__(self):
        super().__init__('gas_events')
        p = self.declare_parameter
        p('mq7_alarm_raw', 30000)        # MQ-7: carbon monoxide
        p('mq4_alarm_raw', 30000)        # MQ-4: methane
        p('warmup_s', 60.0)              # MQ heaters need time: no alarms before
        p('rearm_dist_m', 1.5)
        p('publish_hazard', True)
        p('map_frame', 'map')
        p('base_frame', 'base_footprint')
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.alarm = {'mq7': int(g('mq7_alarm_raw')), 'mq4': int(g('mq4_alarm_raw'))}
        self.detail = {'mq7': 'CO (MQ-7)', 'mq4': 'CH4 (MQ-4)'}
        self.warm_until = time.monotonic() + float(g('warmup_s'))
        self.rearm = float(g('rearm_dist_m'))
        self.pub_hazard = bool(g('publish_hazard'))
        self.map_frame, self.base_frame = str(g('map_frame')), str(g('base_frame'))
        self.armed = {'mq7': True, 'mq4': True}
        self.fired_at = {'mq7': None, 'mq4': None}
        self.odom = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.event_pub = self.create_publisher(String, '/writer/events', 10)
        self.hazard_pub = self.create_publisher(String, '/writer/hazard', 20)
        self.create_subscription(String, '/writer/air', self.on_air, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.get_logger().info(f'gas_events: alarms {self.alarm}, warm-up {g("warmup_s")} s')

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, th)

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
            q = t.transform.rotation
            th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return (t.transform.translation.x, t.transform.translation.y, th)
        except tf2_ros.TransformException:
            return self.odom

    def on_air(self, msg):
        try:
            d = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        if time.monotonic() < self.warm_until:
            return
        pose = self.pose()
        if pose is None:
            return
        for k in ('mq7', 'mq4'):
            raw = int(d.get(k + '_raw', 0))
            if not self.armed[k]:
                fx = self.fired_at[k]
                moved = fx is None or math.hypot(pose[0] - fx[0], pose[1] - fx[1]) >= self.rearm
                if raw < 0.8 * self.alarm[k] and moved:
                    self.armed[k] = True
                continue
            if raw >= self.alarm[k]:
                self.armed[k] = False
                self.fired_at[k] = pose
                self.fire(k, raw, pose)

    def fire(self, k, raw, pose):
        x, y, th = pose
        value = round(min(1.0, raw / 65535.0), 3)
        ev = {'event_type': 'gas', 'value': value, 'range_m': 0.0, 'bearing_rad': 0.0,
              'x': round(x, 3), 'y': round(y, 3), 'theta': round(th, 3),
              'event_x': round(x, 3), 'event_y': round(y, 3), 'timestamp': time.time(),
              'source': 'gas_events', 'detail': f'{self.detail[k]} raw {raw}'}
        m = String()
        m.data = json.dumps(ev)
        self.event_pub.publish(m)
        if self.pub_hazard:
            h = String()
            h.data = json.dumps({'type': 'gas', 'x': round(x, 3), 'y': round(y, 3), 'range': 0.0,
                                 'bearing': 0.0, 'stamp': self.get_clock().now().nanoseconds * 1e-9,
                                 'source': 'gas_events'})
            self.hazard_pub.publish(h)
        self.get_logger().warning(f'GAS EVENT {self.detail[k]} raw {raw} at ({x:.2f}, {y:.2f})')


def main():
    rclpy.init()
    node = GasEvents()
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
