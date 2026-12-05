#!/usr/bin/env python3
"""
esp32_test.py - tests and calibration of the Writer's ESP32 (ENSIT 4WD, TT motors) - v2
=======================================================================================
Run it on the LAPTOP while you wire and test (the Pi stays out of it), later on the Pi:
    python3 esp32_test.py /dev/ttyUSB0      (laptop: the port PlatformIO showed)
    python3 esp32_test.py                    (Pi: /dev/esp32)

Only one program may use the port: close PlatformIO's monitor and stop the robot launch.
Wheels in the air (robot on a box) unless a test says FLOOR.
Measured values are sent to the ESP32 at once; type s (SAVE) to keep them after power-off.
"""
import math
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/esp32'


class Esp:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.1)
        print(f'Opened {port}. The ESP32 restarts and measures its gyro: do not touch the robot for 3 s...')
        time.sleep(3.0)
        self.s.reset_input_buffer()

    def send(self, line):
        self.s.write((line + '\n').encode())

    def lines(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            raw = self.s.readline()
            if raw:
                yield raw.decode(errors='ignore').strip()

    def ask(self, line, prefix, seconds=2.0):
        self.send(line)
        for ln in self.lines(seconds):
            if ln.startswith(prefix) or ln.startswith('ERR'):
                return ln
        return None

    def cfg(self):
        ln = self.ask('GET', 'CFG')
        return {k: float(v) for k, v in (kv.split('=') for kv in ln.split()[1:])} if ln else {}

    def set(self, name, value):
        print('   ->', self.ask(f'SET {name} {value}', 'OK SET'))

    def last(self, prefix, seconds=1.5):
        val = None
        for ln in self.lines(seconds):
            if ln.startswith(prefix + ' '):
                val = ln
        return val

    def stop(self):
        self.send('M 0 0')
        time.sleep(0.05)
        self.send('V 0 0')

    def drive_raw(self, left, right, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.send(f'M {left} {right}')
            time.sleep(0.1)
        self.stop()


def yes(q):
    return input(q + ' [y/n] ').strip().lower().startswith('y')


def t1_link(e):
    print('\n[1] LINK AND WHAT IS CONNECTED')
    print('   ', e.ask('PING', 'OK PONG'))
    print('   ', e.ask('STATUS', 'OK STATUS'))
    print('   ', e.ask('SCAN', 'OK SCAN'))
    n = sum(1 for ln in e.lines(3.0) if ln.startswith('E '))
    print(f'   {n / 3:.0f} E lines per second (expect 45-50)')
    print('   I2C addresses: 0x27 or 0x3F = LCD, 0x68 = IMU, 0x38 = AHT20, 0x76/0x77 = BME280/BMP280')
    print('   PASS' if n >= 120 else '   FAIL: firmware, cable or port')


def t2_motor_limit(e):
    print('\n[2] MOTOR VOLTAGE LIMIT (protects the yellow TT motors, rated 3-6 V)')
    b = e.last('B', 2.5)
    mv = int(b.split()[1]) if b else 0
    if mv == 0:
        v = float(input('   No battery reading (divider not wired yet). Type the battery voltage from the multimeter: '))
    else:
        v = mv / 1000.0
        print(f'   battery {v:.2f} V')
    usable = max(1.0, v - 2.0)                 # an L298N loses about 2 V
    pct = min(100, round(6.5 / usable * 100))
    print(f'   the motors get about {usable:.1f} V at 100 %; limit max_pwm = {pct} %')
    e.set('max_pwm', pct)


def t3_direction(e):
    print('\n[3] MOTOR DIRECTION (wheels in the air)')
    cfg = e.cfg()
    for side, name, key in ((0, 'LEFT', 'inv_ml'), (1, 'RIGHT', 'inv_mr')):
        input(f'   Press Enter: the {name} wheels turn for 2 s. Watch both of them.')
        e.drive_raw(60 if side == 0 else 0, 60 if side == 1 else 0, 2.0)
        if yes(f'   Did BOTH {name} wheels turn FORWARD (the direction the robot drives forward)?'):
            continue
        if yes(f'   Did BOTH {name} wheels turn BACKWARD?'):
            e.set(key, 0 if cfg.get(key, 0) else 1)
            print('   Flipped in software. Run test 3 again to check.')
        else:
            print(f'   One {name} wheel turns against the other (or does not turn): SWITCH OFF the motor power,\n'
                  f'   swap the 2 wires of THAT motor on its L298N OUT terminals, and run test 3 again.')


def t4_deadband(e):
    print('\n[4] MINIMUM POWER: the % where the wheels start turning (wheels in the air)')
    found = []
    for side, name in ((0, 'LEFT'), (1, 'RIGHT')):
        print(f'   {name} side: power rises 5 % per second. Press Ctrl+C the moment BOTH wheels turn.')
        input('   Press Enter to start.')
        pct = 15
        try:
            while pct <= 100:
                print(f'   {pct} %', end='\r')
                e.drive_raw(pct if side == 0 else 0, pct if side == 1 else 0, 1.0)
                pct += 5
        except KeyboardInterrupt:
            e.stop()
            print(f'\n   {name} starts at about {pct} %')
            found.append(pct)
    if found:
        m = max(found) + 5
        print(f'   min_pwm = {m} (the higher side + 5)')
        e.set('min_pwm', m)


def t5_speed(e):
    print('\n[5] SPEED CALIBRATION, ON THE FLOOR (no encoders: the ESP32 trusts the commanded speed)')
    radius = float(input('   wheel radius in metres (TT wheel 66 mm: 0.033): ') or 0.033)
    tpr = 1000.0
    for attempt in range(1, 6):
        cfg = e.cfg()
        tps = 0.15 / (2 * math.pi * radius / tpr)
        input(f'   Run {attempt}: put the robot at a tape mark, pointing along a free 1.5 m. Press Enter: '
              '"0.15 m/s for 5 s" = 0.75 m.')
        end = time.time() + 5.0
        while time.time() < end:
            e.send(f'V {tps:.0f} {tps:.0f}')
            time.sleep(0.1)
        e.stop()
        d = input('   Distance really driven, in metres (Enter = stop calibrating): ').strip()
        if not d:
            break
        d = float(d)
        new = cfg.get('max_tps', 1000) * d / 0.75
        print(f'   max_tps {cfg.get("max_tps", 1000):.0f} -> {new:.0f}')
        e.set('max_tps', round(new))
        if abs(d - 0.75) < 0.04:
            print('   PASS: within 4 cm. Launch with ticks_per_rev:=1000 and your wheel_radius.')
            break


def t6_imu(e):
    print('\n[6] IMU, ON THE FLOOR')
    st = e.ask('STATUS', 'OK STATUS')
    print('   ', st)
    if not st or 'imu=none' in st:
        print('   No IMU found: check VCC 3.3 V, GND, SDA GPIO 21, SCL GPIO 22 (test 1 SCAN must show 0x68).')
        return
    print('   ', e.ask('IMUCAL', 'OK IMUCAL', 4.0))
    e.send('Z')
    input('   Put a tape line along the robot. Turn the robot by hand exactly 90 deg to the LEFT (counter-'
          'clockwise seen from above), slowly. Press Enter when done.')
    ln = e.last('I', 1.0)
    yaw = int(ln.split()[1]) / 1000.0 if ln else float('nan')
    print(f'   IMU says {math.degrees(yaw):.1f} deg (expect +90, within 3 deg)')
    print('   PASS' if abs(math.degrees(yaw) - 90) < 5 else
          '   FAIL: negative = the robot was moving while the ESP32 started (redo with IMUCAL); '
          'far off = loose IMU (glue it flat)')
    input('   Now lift ONE side of the robot about 45 deg and hold it. Press Enter.')
    ln = e.last('E', 1.0)
    t = e.last('I', 1.0)
    tilt = int(t.split()[3]) / 10.0 if t else 0
    flags = int(ln.split()[7]) if ln else 0
    print(f'   tilt {tilt:.0f} deg, tilt stop {"ACTIVE (pass)" if flags & 16 else "not active"}. Put it down.')


def t7_ultra(e):
    print('\n[7] ULTRASONIC: hold a book at 20, 50 and 100 cm (tape measure). 15 s.')
    t_print = 0
    for ln in e.lines(15.0):
        if ln.startswith('E ') and time.time() - t_print > 0.5:
            t_print = time.time()
            f = ln.split()
            us = int(f[6])
            txt = 'no echo at all (wiring!)' if us == -1 else ('nothing within 4 m' if us == 9999 else f'{us / 10:.1f} cm')
            print(f'   {txt}' + ('   [forward STOP active]' if int(f[7]) & 1 else ''))


def t8_temp(e):
    print('\n[8] TEMPERATURE / HUMIDITY: 20 s. Hold the sensor in your fingers, then breathe on it.')
    names = {'1': 'AHT', '2': 'BME280', '3': 'BMP280', '4': 'DHT', '5': 'IMU chip (no real sensor found)'}
    for ln in e.lines(20.0):
        if ln.startswith('T '):
            t, h, p, src = ln.split()[1:5]
            print(f'   {int(t) / 10:.1f} C' + ('' if int(h) < 0 else f'   {int(h) / 10:.1f} %RH') +
                  ('' if int(p) < 0 else f'   {int(p) / 10:.1f} hPa') + f'   ({names.get(src, "?")})')
    print('   PASS: temperature rises with your fingers, humidity rises when you breathe.')


def t9_battery(e):
    print('\n[9] BATTERY VOLTAGE (47k/10k divider on GPIO 36 = VP)')
    cfg = e.cfg()
    b = e.last('B', 2.5)
    mv = int(b.split()[1]) if b else 0
    print(f'   ESP32 reads {mv / 1000:.2f} V')
    real = input('   Multimeter reading in volts (Enter = skip): ').strip()
    if real and mv:
        k = cfg.get('vbat_k', 5.7) * float(real) / (mv / 1000.0)
        e.set('vbat_k', round(k, 3))
    cells = input('   Battery cells (2 for 7.4 V, 3 for 11.1 V; Enter = keep): ').strip()
    if cells:
        e.set('cells', int(cells))


def t10_lcd(e):
    print('\n[10] LCD')
    e.send('L0 Living Map LCD')
    e.send('L1 0123456789ABCDEF')
    e.send('L2 line 3 of 4')
    e.send('L3 line 4 of 4')
    time.sleep(1.0)
    if not yes('   Does the LCD show "Living Map LCD" and "0123456789ABCDEF"?'):
        print('   Light but no text: turn the blue contrast screw on the back slowly.\n'
              '   No light at all: LCD VCC must be 5 V (ESP32 VIN). Test 1 SCAN must show 0x27 or 0x3F.\n'
              '   20x4 screen: SET lcd_cols 20, SET lcd_rows 4, SAVE, press EN.')
    e.send('LC')


def t11_extras(e):
    print('\n[11] BUZZER AND HEADLIGHT')
    e.send('BZ 300')
    if not yes('   Did the buzzer beep?'):
        if yes('   Is it beeping NON-STOP now?'):
            e.set('buzzer', 2)
            print('   It is a low-level-trigger module: set buzzer=2. Run test 11 again.')
        else:
            print('   Check: buzzer + to GPIO 14 (or module I/O), - to GND, VCC to 3V3/VIN for a module.')
    e.send('H 60')
    time.sleep(0.5)
    yes('   Is the headlight on (if you fitted one)?')
    e.send('H 0')


def t12_slots(e):
    print('\n[12] WHEEL SLOT SENSORS (only if you fitted LM393 sensors + 20-slot discs)')
    cfg = e.cfg()
    if int(cfg.get('enc_mode', 0)) != 1:
        if not yes('   Fitted, with DO on GPIO 18 (left) and GPIO 34 (right)?'):
            return
        e.set('enc_mode', 1)
        e.set('enc_mask', 3)
        print('   ', e.ask('SAVE', 'OK SAVE'))
        print('   Now press the ESP32 EN button, quit (q), start this tool again and run test 12 again.')
        return
    print('   Motor power OFF. Tape mark on the left front tyre.')
    e.send('Z')
    input('   Turn the LEFT wheel exactly 10 turns forward by hand, slowly, then press Enter.')
    ln = e.ask('C', 'C ')
    left_raw = abs(int(ln.split()[3])) if ln else 0
    e.send('Z')
    input('   Same with the RIGHT wheel: 10 turns, then press Enter.')
    ln = e.ask('C', 'C ')
    right_raw = abs(int(ln.split()[4])) if ln else 0
    print(f'   left {left_raw / 10:.1f}, right {right_raw / 10:.1f} counts per wheel turn')
    if left_raw and right_raw:
        print(f'   Launch with ticks_per_rev:={(left_raw + right_raw) / 20:.0f} (write it in start_robot.sh)')
        print('   Then redo test 5 with that value instead of 1000, or set max_tps = the top counts/s.')
    else:
        print('   A side counted 0: check its DO wire, VCC 3V3, and that the disc passes through the slot.')


def t13_gas(e):
    print('\n[13] GAS (later): 10 s of MQ readings')
    t_print = 0
    for ln in e.lines(10.0):
        if ln.startswith('E ') and time.time() - t_print > 0.5:
            t_print = time.time()
            f = ln.split()
            print(f'   MQ-7 {f[3]:>6}   MQ-4 {f[4]:>6}')


MENU = [('1', 'link + what is connected', t1_link), ('2', 'motor voltage limit', t2_motor_limit),
        ('3', 'motor direction', t3_direction), ('4', 'minimum power', t4_deadband),
        ('5', 'speed calibration (FLOOR)', t5_speed), ('6', 'IMU (FLOOR)', t6_imu), ('7', 'ultrasonic', t7_ultra),
        ('8', 'temperature / humidity', t8_temp), ('9', 'battery voltage', t9_battery), ('10', 'LCD', t10_lcd),
        ('11', 'buzzer + headlight', t11_extras), ('12', 'wheel slot sensors (optional)', t12_slots),
        ('13', 'gas sensors (later)', t13_gas)]


def main():
    e = Esp(PORT)
    try:
        while True:
            print(f'\n==== ESP32 tests ({PORT}) ====')
            for k, name, _ in MENU:
                print(f'  {k:>2}  {name}')
            print('   g  show settings    s  SAVE settings    q  quit')
            c = input('> ').strip().lower()
            if c == 'q':
                break
            if c == 'g':
                print(' '.join(f'{k}={v:g}' for k, v in e.cfg().items()))
            elif c == 's':
                print('  ', e.ask('SAVE', 'OK SAVE'))
            else:
                for k, _, fn in MENU:
                    if c == k:
                        try:
                            fn(e)
                        finally:
                            e.stop()
    except KeyboardInterrupt:
        pass
    finally:
        e.stop()
        print('\nMotors stopped. Did you save (s)?')


if __name__ == '__main__':
    main()
