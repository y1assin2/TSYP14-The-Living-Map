#!/usr/bin/env python3
"""
radio_tx - Writer robot (real hardware): put each beacon record on the air
=========================================================================
The robot carries a "robot radio": one ESP32-C3 + RFM95W board flashed with the
GATEWAY firmware (beacon_net/firmware/gateway_node, env gateway_c3), on USB.
beacon_record_node publishes every record as a signed 44-byte LMB2 frame on
/writer/beacon_record; this node sends it with the firmware's TX command, right
after the beacon has dropped. The dropped beacons (and any beacon in range)
store it and gossip it to the gateways at the portal.

At start it sends KEY (same mission key as the ONA and the beacons), NAME and
TIME, and turns the firmware's raw receive lines off.
If the 1 % duty-cycle budget is used up (ERR TX duty-cycle...), the frame waits
in a queue and is retried every `retry_s` seconds: nothing is lost.
"""
import json
import threading
import time
from collections import deque

import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import String


class RadioTx(Node):
    def __init__(self):
        super().__init__('radio_tx')
        p = self.declare_parameter
        p('port', '/dev/robot_radio')
        p('key', 'demo')                 # 'demo' or 32 hex characters, the SAME everywhere
        p('name', 'writer')
        p('retry_s', 5.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.ser = serial.Serial(str(g('port')), 115200, timeout=0.2)
        time.sleep(2.0)                  # the ESP32-C3 may reboot when the port opens
        self.retry = float(g('retry_s'))
        self.queue = deque()
        self.waiting = False
        self.t_try = 0.0
        self.lock = threading.Lock()
        for cmd in (f'KEY {g("key")}', f'NAME {g("name")}', f'TIME {int(time.time())}', 'RAW 0'):
            self._send(cmd)
        self.create_subscription(String, '/writer/beacon_record', self.on_record, 50)
        self.status_pub = self.create_publisher(String, '/writer/radio_status', 10)
        self.create_timer(0.5, self.pump)
        self.create_timer(60.0, lambda: self._send(f'TIME {int(time.time())}'))
        threading.Thread(target=self.reader, daemon=True).start()
        self.get_logger().info(f'radio_tx on {g("port")} (key {"demo" if g("key") == "demo" else "set"})')

    def _send(self, line):
        with self.lock:
            self.ser.write((line + '\n').encode())

    def on_record(self, msg):
        try:
            frame = json.loads(msg.data).get('frame', '')
        except (json.JSONDecodeError, TypeError, AttributeError):
            frame = ''
        if len(frame) != 88:
            self.get_logger().error('record without an 88-hex frame, ignored')
            return
        self.queue.append(frame)

    def pump(self):
        if not self.queue or self.waiting:
            return
        if time.monotonic() - self.t_try < 0.3:
            return
        self.waiting = True
        self.t_try = time.monotonic()
        self._send('TX ' + self.queue[0])

    def reader(self):
        while rclpy.ok():
            try:
                line = self.ser.readline().decode(errors='ignore').strip()
            except serial.SerialException as e:
                self.get_logger().error(f'serial error: {e}')
                time.sleep(1.0)
                continue
            if not line:
                if self.waiting and time.monotonic() - self.t_try > 3.0:
                    self.waiting = False          # no answer: try again
                continue
            if line.startswith('OK TX'):
                if self.queue:
                    self.queue.popleft()
                self.waiting = False
                self._status('sent', line)
            elif line.startswith('ERR TX'):
                self.get_logger().warning(f'{line} - retry in {self.retry:.0f} s')
                self.t_try = time.monotonic() + self.retry
                self.waiting = False
                self._status('retry', line)
            elif line.startswith('ERR'):
                self.get_logger().warning(f'radio: {line}')

    def _status(self, state, line):
        m = String()
        m.data = json.dumps({'state': state, 'queued': len(self.queue), 'line': line})
        self.status_pub.publish(m)


def main():
    rclpy.init()
    node = RadioTx()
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
