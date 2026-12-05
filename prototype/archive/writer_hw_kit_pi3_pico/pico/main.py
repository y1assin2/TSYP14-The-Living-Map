# Living Map - Writer robot motor controller (Raspberry Pi Pico, MicroPython)
# ===========================================================================
# The Pico does the fast, timing-critical work; the Raspberry Pi 3 does ROS 2.
#   - counts the wheel encoder pulses (interrupts)
#   - holds each wheel at the speed the Pi asks for (PI controller + feed-forward)
#   - drives the beacon-dispenser servo
#   - reads the two MQ gas sensors (ADC)
#   - STOPS THE MOTORS if the Pi goes quiet for WATCHDOG_MS (safety)
#
# Link: USB cable to the Pi (it appears as /dev/ttyACM0, or /dev/pico with our
# udev rule), text lines, 115200 (the baud rate is ignored on USB).
#
# Pi -> Pico (one command per line):
#   V <left> <right>   wheel speed targets in encoder ticks per second
#   M <left> <right>   raw motor power, -100..100 % (tests only, no speed control)
#   S <deg>            servo angle 0..180 (dispenser: 0 = rest, 180 = push out)
#   R 0|1              stop / start the 50 Hz "E" stream (handy in a terminal)
#   C                  print the counters once
#   Z                  reset both counters to 0
#   G <kp> <ki>        change the speed-loop gains (tuning)
# Pico -> Pi:
#   E <left_ticks> <right_ticks> <mq7_raw> <mq4_raw> <ms>   50 times a second
#   OK ... / ERR ...   answers to commands
#
# Edit the CONFIG block if your wiring or motors differ, then save this file
# to the Pico as main.py (Thonny: File > Save as > Raspberry Pi Pico > main.py).

import sys
import time
import select
from machine import Pin, PWM, ADC

# ------------------------------------------------------------------ CONFIG
PIN_PWMA, PIN_AIN1, PIN_AIN2 = 2, 3, 4      # TB6612 channel A = LEFT motor
PIN_BIN1, PIN_BIN2, PIN_PWMB = 5, 6, 7      # TB6612 channel B = RIGHT motor
PIN_STBY = 8
PIN_ENC_LA, PIN_ENC_LB = 10, 11             # left encoder  C1 / C2
PIN_ENC_RA, PIN_ENC_RB = 12, 13             # right encoder C1 / C2
PIN_SERVO = 15
ADC_MQ7, ADC_MQ4 = 26, 27                   # GP26 = ADC0, GP27 = ADC1 (through the dividers!)

# Flip these if a wheel turns the wrong way or counts backwards (Part 5 tests)
INVERT_MOTOR_L, INVERT_MOTOR_R = False, True
INVERT_ENC_L, INVERT_ENC_R = False, True

MAX_TPS = 1500.0      # ticks/s of a wheel at 100 % power (measure it in test 5.3, then set it)
KP, KI = 0.0006, 0.004   # speed loop gains (power fraction per tick/s)
LOOP_MS = 20          # 50 Hz control and report
WATCHDOG_MS = 500     # no command for this long -> motors stop
PWM_FREQ = 20000      # 20 kHz: silent motors
SERVO_MIN_US, SERVO_MAX_US = 500, 2400    # MG90S pulse range for 0..180 deg
# -------------------------------------------------------------------------

led = Pin('LED', Pin.OUT)
stby = Pin(PIN_STBY, Pin.OUT, value=1)


class Motor:
    def __init__(self, pwm_pin, in1, in2, invert):
        self.pwm = PWM(Pin(pwm_pin))
        self.pwm.freq(PWM_FREQ)
        self.in1 = Pin(in1, Pin.OUT, value=0)
        self.in2 = Pin(in2, Pin.OUT, value=0)
        self.invert = invert
        self.set(0.0)

    def set(self, power):
        """power -1.0 .. 1.0 (0 = short brake)."""
        if self.invert:
            power = -power
        power = max(-1.0, min(1.0, power))
        if power > 0:
            self.in1.value(1); self.in2.value(0)
        elif power < 0:
            self.in1.value(0); self.in2.value(1)
        else:
            self.in1.value(1); self.in2.value(1)       # brake
        self.pwm.duty_u16(int(abs(power) * 65535))


class Encoder:
    """Counts rising edges of channel A; channel B gives the direction.
    One count per encoder pulse: ticks per wheel turn = 11 x gear ratio for a
    JGA25-370 (measure it in test 5.3)."""
    def __init__(self, pin_a, pin_b, invert):
        self.a = Pin(pin_a, Pin.IN, Pin.PULL_UP)
        self.b = Pin(pin_b, Pin.IN, Pin.PULL_UP)
        self.step = -1 if invert else 1
        self.count = 0
        self.a.irq(trigger=Pin.IRQ_RISING, handler=self._edge, hard=True)

    def _edge(self, _pin):
        if self.b.value():
            self.count -= self.step
        else:
            self.count += self.step


class SpeedLoop:
    def __init__(self, motor):
        self.motor = motor
        self.target = 0.0
        self.speed = 0.0
        self.integ = 0.0
        self.last = 0

    def update(self, count, dt):
        raw = (count - self.last) / dt
        self.last = count
        self.speed = 0.6 * self.speed + 0.4 * raw          # light low-pass
        if self.target == 0.0:
            self.integ = 0.0
            self.motor.set(0.0)
            return
        err = self.target - self.speed
        out = self.target / MAX_TPS + KP * err + KI * self.integ
        if -1.0 < out < 1.0 or (out >= 1.0 and err < 0) or (out <= -1.0 and err > 0):
            self.integ += err * dt                          # no wind-up while saturated
        self.motor.set(out)


mot_l = Motor(PIN_PWMA, PIN_AIN1, PIN_AIN2, INVERT_MOTOR_L)
mot_r = Motor(PIN_PWMB, PIN_BIN1, PIN_BIN2, INVERT_MOTOR_R)
enc_l = Encoder(PIN_ENC_LA, PIN_ENC_LB, INVERT_ENC_L)
enc_r = Encoder(PIN_ENC_RA, PIN_ENC_RB, INVERT_ENC_R)
loop_l, loop_r = SpeedLoop(mot_l), SpeedLoop(mot_r)
servo = PWM(Pin(PIN_SERVO))
servo.freq(50)
mq7, mq4 = ADC(ADC_MQ7), ADC(ADC_MQ4)


def servo_deg(deg):
    deg = max(0.0, min(180.0, float(deg)))
    us = SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * deg / 180.0
    servo.duty_ns(int(us * 1000))


servo_deg(0)

mode = 'stop'          # 'stop' | 'speed' | 'raw'
raw_l = raw_r = 0.0
stream = True
last_cmd = time.ticks_ms()
poll = select.poll()
poll.register(sys.stdin, select.POLLIN)
buf = ''


def stop_all():
    global mode
    mode = 'stop'
    loop_l.target = loop_r.target = 0.0
    mot_l.set(0.0)
    mot_r.set(0.0)


def handle(line):
    global mode, raw_l, raw_r, stream, last_cmd, KP, KI
    parts = line.split()
    if not parts:
        return
    c = parts[0].upper()
    try:
        if c == 'V':
            loop_l.target, loop_r.target = float(parts[1]), float(parts[2])
            mode = 'speed'
            last_cmd = time.ticks_ms()
        elif c == 'M':
            raw_l, raw_r = float(parts[1]) / 100.0, float(parts[2]) / 100.0
            mode = 'raw'
            last_cmd = time.ticks_ms()
            print('OK M', parts[1], parts[2])
        elif c == 'S':
            servo_deg(parts[1])
            print('OK S', parts[1])
        elif c == 'R':
            stream = parts[1] != '0'
            print('OK R', 1 if stream else 0)
        elif c == 'C':
            print('C', enc_l.count, enc_r.count)
        elif c == 'Z':
            enc_l.count = enc_r.count = 0
            loop_l.last = loop_r.last = 0
            print('OK Z')
        elif c == 'G':
            KP, KI = float(parts[1]), float(parts[2])
            print('OK G', KP, KI)
        else:
            print('ERR unknown command', c)
    except (IndexError, ValueError):
        print('ERR bad command', line)


print('OK boot living-map pico')
t_prev = time.ticks_ms()
while True:
    # read every complete line waiting on USB
    while poll.poll(0):
        ch = sys.stdin.read(1)
        if ch in ('\n', '\r'):
            if buf:
                handle(buf)
            buf = ''
        elif len(buf) < 64:
            buf += ch
    now = time.ticks_ms()
    if mode != 'stop' and time.ticks_diff(now, last_cmd) > WATCHDOG_MS:
        stop_all()                                  # the Pi went quiet: stop
    if time.ticks_diff(now, t_prev) >= LOOP_MS:
        dt = time.ticks_diff(now, t_prev) / 1000.0
        t_prev = now
        cl, cr = enc_l.count, enc_r.count
        if mode == 'speed':
            loop_l.update(cl, dt)
            loop_r.update(cr, dt)
        else:
            loop_l.last, loop_r.last = cl, cr
            if mode == 'raw':
                mot_l.set(raw_l)
                mot_r.set(raw_r)
        led.value(1 if mode != 'stop' else (now // 500) % 2)    # blink = waiting, on = driving
        if stream:
            print('E', cl, cr, mq7.read_u16(), mq4.read_u16(), now)
