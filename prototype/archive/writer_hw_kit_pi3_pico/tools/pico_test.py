#!/usr/bin/env python3
"""
pico_test.py - bench tests for the Writer's Pico (run on the Raspberry Pi, no ROS needed)
=========================================================================================
    python3 pico_test.py              (uses /dev/pico, or give the port: python3 pico_test.py /dev/ttyACM0)

LIFT THE ROBOT so the wheels turn in the air before any motor test.
Each test prints what to check and what to change in main.py if it fails.
"""
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/pico'


class Pico:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.2)
        time.sleep(0.5)
        self.s.reset_input_buffer()

    def send(self, line):
        self.s.write((line + '\n').encode())

    def lines(self, seconds):
        end, out = time.time() + seconds, []
        while time.time() < end:
            l = self.s.readline().decode(errors='ignore').strip()
            if l:
                out.append(l)
        return out

    def last_e(self, seconds=0.3):
        es = [l.split() for l in self.lines(seconds) if l.startswith('E ')]
        return [int(v) for v in es[-1][1:]] if es else None

    def counts(self):
        self.send('R 0')
        time.sleep(0.2)
        self.s.reset_input_buffer()
        self.send('C')
        for l in self.lines(0.5):
            if l.startswith('C '):
                _, a, b = l.split()
                return int(a), int(b)
        return None

    def run_raw(self, l, r, seconds):
        """Raw power, refreshed every 0.1 s (the Pico stops after 0.5 s without a command)."""
        end = time.time() + seconds
        while time.time() < end:
            self.send(f'M {l} {r}')
            time.sleep(0.1)
        self.send('M 0 0')


def ask(msg):
    return input(f'\n>>> {msg} [Enter] ')


def t1_link(p):
    print('\n1. LINK: the Pico must stream "E ..." lines 50 times a second')
    p.send('R 1')
    e = [l for l in p.lines(1.0) if l.startswith('E ')]
    print(f'   {len(e)} lines in 1 s (expect 40-50). Example: {e[-1] if e else "none"}')
    print('   PASS' if len(e) >= 30 else '   FAIL: is main.py saved on the Pico? Unplug/replug the Pico.')


def t2_motors(p):
    print('\n2. MOTOR DIRECTION and ENCODER SIGN (wheels in the air)')
    for name, l, r in (('LEFT', 30, 0), ('RIGHT', 0, 30)):
        ask(f'{name} wheel will turn FORWARD at 30 % for 2 s. Watch it')
        p.send('Z')
        p.run_raw(l, r, 2.0)
        c = p.counts()
        ok = input(f'   Did the {name} wheel turn so the robot would go FORWARD? (y/n) ').strip().lower() == 'y'
        idx = 0 if name == 'LEFT' else 1
        print(f'   counts: left {c[0]}, right {c[1]}')
        if not ok:
            print(f'   -> in main.py flip INVERT_MOTOR_{name[0]} (True <-> False), save, test again')
        elif c[idx] <= 0:
            print(f'   -> wheel OK but it counted {c[idx]}: flip INVERT_ENC_{name[0]} in main.py'
                  if c[idx] < 0 else '   -> NO counts: check the encoder wires (C1, C2, VCC 3.3 V, GND)')
        else:
            print('   PASS')
    p.send('R 1')


def t3_ticks(p):
    print('\n3. TICKS PER WHEEL TURN (by hand, motors off)')
    print('   Put a tape mark on each tyre. You will turn ONE wheel 10 full turns FORWARD, slowly.')
    res = []
    for name, idx in (('LEFT', 0), ('RIGHT', 1)):
        p.send('Z')
        ask(f'Turn the {name} wheel exactly 10 turns forward, then press Enter')
        c = p.counts()
        res.append(abs(c[idx]) / 10.0)
        print(f'   {name}: {c[idx]} counts -> {abs(c[idx]) / 10.0:.1f} ticks per turn')
    print(f'\n   ticks_per_rev = {sum(res) / 2:.1f}   (write it down: launch argument ticks_per_rev)')
    if abs(res[0] - res[1]) > 0.03 * max(res):
        print('   WARNING: left and right differ by more than 3 %: count again, or the gearboxes differ')
    p.send('R 1')


def t4_max_speed(p):
    print('\n4. TOP SPEED (wheels in the air, 100 % power, 2 s)')
    ask('Both wheels will run at full power')
    p.send('Z')
    p.send('R 0')
    t0 = time.time()
    p.run_raw(100, 100, 2.0)
    dt = time.time() - t0
    c = p.counts()
    tps = (abs(c[0]) + abs(c[1])) / 2.0 / dt
    print(f'   about {tps:.0f} ticks/s at full power (on the battery you will use)')
    print(f'   -> in main.py set MAX_TPS = {0.9 * tps:.0f}  (90 % of it), save')
    p.send('R 1')


def t5_speed_loop(p, ticks_per_rev):
    print('\n5. SPEED CONTROL (wheels in the air)')
    target = float(input('   target in ticks/s (try 40 % of MAX_TPS): ') or '500')
    ask(f'Both wheels at {target:.0f} ticks/s for 4 s; press a wheel lightly with a finger')
    p.send('R 1')
    p.s.reset_input_buffer()
    samples, prev = [], None
    end = time.time() + 4.0
    while time.time() < end:
        p.send(f'V {target} {target}')
        for l in p.lines(0.1):
            if l.startswith('E '):
                v = [int(x) for x in l.split()[1:]]
                if prev:
                    dt = ((v[4] - prev[4]) % (1 << 30)) / 1000.0
                    if dt > 0:
                        samples.append(((v[0] - prev[0]) / dt, (v[1] - prev[1]) / dt))
                prev = v
    p.send('V 0 0')
    tail = samples[len(samples) // 3:]
    if not tail:
        print('   FAIL: no data')
        return
    l = sum(s[0] for s in tail) / len(tail)
    r = sum(s[1] for s in tail) / len(tail)
    print(f'   measured: left {l:.0f}, right {r:.0f} ticks/s (target {target:.0f})')
    print('   PASS' if abs(l - target) < 0.1 * target and abs(r - target) < 0.1 * target else
          '   FAIL: check MAX_TPS (test 4); if it oscillates lower KP; if it stays low raise KI')
    if ticks_per_rev:
        print(f'   = {l / ticks_per_rev * 60:.0f} wheel rpm')


def t6_servo(p):
    print('\n6. DISPENSER SERVO')
    for deg in (0, 90, 180, 0):
        ask(f'servo to {deg} deg')
        p.send(f'S {deg}')
    print('   0 = pusher fully back, 180 = beacon pushed out. If reversed or short, change')
    print('   servo_rest_deg / servo_drop_deg in base_bridge (or SERVO_MIN_US/MAX_US in main.py)')


def t7_gas(p):
    print('\n7. GAS SENSORS (MQ heaters need 2-3 min to warm up; clean air first)')
    p.send('R 1')
    end = time.time() + 20
    while time.time() < end:
        e = p.last_e(0.5)
        if e:
            print(f'   MQ-7 raw {e[2]:6d}   MQ-4 raw {e[3]:6d}')
        time.sleep(0.5)
    print('   Clean air: steady numbers. Then hold a lighter (gas, NOT lit) near the MQ-4 for 2 s:')
    print('   the number must rise a lot. Alarm level = clean value + 8000 (launch args mq7/mq4_alarm_raw)')


def main():
    p = Pico(PORT)
    tpr = 0.0
    menu = {'1': t1_link, '2': t2_motors, '3': t3_ticks, '4': t4_max_speed, '6': t6_servo, '7': t7_gas}
    while True:
        print('\n1 link  2 motor+encoder direction  3 ticks per turn  4 top speed  5 speed control'
              '  6 servo  7 gas  q quit')
        c = input('test: ').strip().lower()
        if c == 'q':
            p.send('V 0 0')
            break
        if c == '5':
            tpr = float(input('   ticks_per_rev from test 3 (Enter to skip): ') or '0')
            t5_speed_loop(p, tpr)
        elif c in menu:
            menu[c](p)


if __name__ == '__main__':
    main()
