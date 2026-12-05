#!/usr/bin/env python3
"""
esp32_lcd_ip.py - show the Pi's name and IP address on the robot's LCD at boot
==============================================================================
The LCD is wired to the ESP32, so the Pi sends the text over USB (L0 / L1 lines).
Run by esp32-lcd-ip.service at every boot, before the robot launch. By hand:
    python3 ~/tools/esp32_lcd_ip.py
"""
import socket
import subprocess
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/esp32'


def ip_address():
    for _ in range(45):                       # Wi-Fi can take a while at boot
        out = subprocess.run(['hostname', '-I'], capture_output=True, text=True).stdout.split()
        ips = [a for a in out if '.' in a and not a.startswith('127.')]
        if ips:
            return ips[0]
        time.sleep(1.0)
    return 'no network'


def main():
    ip = ip_address()
    for _ in range(30):                       # wait for /dev/esp32 to appear
        try:
            s = serial.Serial()
            s.port, s.baudrate, s.timeout = PORT, 115200, 0.2
            s.dtr = False                     # try not to restart the ESP32
            s.rts = False
            s.open()
            break
        except (serial.SerialException, OSError):
            time.sleep(1.0)
    else:
        print(f'{PORT} not found')
        return
    time.sleep(3.0)                           # in case it restarted anyway
    for line in (f'L0 {socket.gethostname()} ready', f'L1 {ip}', 'L2 ssh robot@' + ip, 'L3 waiting for ROS'):
        s.write((line + '\n').encode())
        time.sleep(0.05)
    time.sleep(0.5)
    s.close()
    print(f'LCD: {socket.gethostname()} {ip}')


if __name__ == '__main__':
    main()
