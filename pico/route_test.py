# route_test.py -- standalone (imports nothing from the other project files). Runs on the Pico 2.
# Needs the ESP32 running esp32/main.py so pose frames arrive on UART0 (GP0 TX, GP1 RX).
#
# 1. prints which x zone the OTV is in
# 2. rotates to face +y (normal to the line y = 2)        -- small turn bursts, re-check the vision system each time
# 3. drives forward until y = 1.9
# 4. rotates right 90 degrees (to face +x)
# 5. drives forward until x has increased by DEL_X
# 6. stops and ends
from machine import Pin, PWM, UART
from time import ticks_ms, ticks_diff, sleep_ms
from math import pi

# ---------------- settings ----------------
UART_BAUD = 115200
PIN_UART_TX, PIN_UART_RX = 0, 1
PIN_M1A, PIN_M1B, PIN_M2A, PIN_M2B = 9, 8, 7, 6
LEFT_IS_M1 = True                  # False if M2 is your left wheel
INVERT_LEFT = False                # True if "forward" spins that wheel backwards
INVERT_RIGHT = False

THETA_TOL = 0.1                    # rad, either side of the target heading
TURN_SPEED = 0.5                   # 0..1
TURN_BURST_MS = 60                 # how long each little turn lasts
SETTLE_MS = 200                    # pause after each burst before reading the vision system
DRIVE_SPEED = 0.5                  # 0..1

FACE_Y_THETA = pi / 2              # facing the line y = 2 (+y direction)
TARGET_Y = 1.9                     # m
DEL_X = 2.0                        # m, distance to advance in x after the right turn

# ---------------- hardware ----------------
uart = UART(0, baudrate=UART_BAUD, tx=Pin(PIN_UART_TX), rx=Pin(PIN_UART_RX), rxbuf=512)
m1a, m1b, m2a, m2b = (PWM(Pin(p)) for p in (PIN_M1A, PIN_M1B, PIN_M2A, PIN_M2B))
for _p in (m1a, m1b, m2a, m2b):
    _p.freq(10000)
    _p.duty_u16(0)


def _motor(a, b, s):
    s = max(-1.0, min(1.0, s))
    d = int(abs(s) * 65535)
    a.duty_u16(d if s > 0 else 0)
    b.duty_u16(d if s < 0 else 0)


def drive(left, right):
    if INVERT_LEFT:
        left = -left
    if INVERT_RIGHT:
        right = -right
    _motor(m1a, m1b, left if LEFT_IS_M1 else right)
    _motor(m2a, m2b, right if LEFT_IS_M1 else left)


def stop():
    drive(0, 0)


# ---------------- vision system (pose frames from the ESP32) ----------------
_buf = b""


def _parse(line):
    """Frame: P,x,y,theta,visible*HH  (HH = XOR checksum). Returns (x, y, theta) or None."""
    try:
        payload, _, hh = line.strip().decode().rpartition("*")
        c = 0
        for b in payload.encode():
            c ^= b
        if "%02X" % c != hh.upper():
            return None
        p = payload.split(",")
        if p[0] != "P" or p[4] != "1":
            return None
        x, y, th = float(p[1]), float(p[2]), float(p[3])
        return (x, y, th) if x >= 0 else None
    except Exception:
        return None


def read_pose(timeout_ms=1000):
    """Throws away anything old, then waits for the next fresh pose. None if the marker isn't seen in time."""
    global _buf
    n = uart.any()
    if n:
        uart.read(n)
    _buf = b""
    t0 = ticks_ms()
    while ticks_diff(ticks_ms(), t0) < timeout_ms:
        n = uart.any()
        if n:
            _buf += uart.read(n)
            while b"\n" in _buf:
                line, _buf = _buf.split(b"\n", 1)
                pose = _parse(line)
                if pose:
                    return pose
        sleep_ms(2)
    return None


# ---------------- the three pieces ----------------
def x_zone(x):
    if x < 1:
        return "0 to 1"
    if x < 2:
        return "1 to 2"
    if x < 3:
        return "2 to 3"
    if x <= 3.2:
        return "3 to 3.2"
    return "past 3.2"


def wrap(a):
    while a > pi:
        a -= 2 * pi
    while a <= -pi:
        a += 2 * pi
    return a


def rotate_to(target):
    """Turn a little, stop, check the vision system, repeat until within THETA_TOL of target."""
    while True:
        pose = read_pose()
        if pose is None:
            stop()
            print("lost the marker while rotating")
            return False
        err = wrap(target - pose[2])
        print("theta %.2f  target %.2f  err %.2f" % (pose[2], target, err))
        if abs(err) <= THETA_TOL:
            return True
        s = TURN_SPEED if err > 0 else -TURN_SPEED      # err > 0 = turn counter-clockwise (left)
        drive(-s, s)
        sleep_ms(TURN_BURST_MS)
        stop()
        sleep_ms(SETTLE_MS)


def forward_until_y(y_target):
    while True:
        pose = read_pose()
        if pose is None:
            stop()
            print("lost the marker while driving")
            return False
        if pose[1] >= y_target:
            stop()
            print("reached y = %.2f" % pose[1])
            return True
        drive(DRIVE_SPEED, DRIVE_SPEED)


def forward_del_x(del_x):
    start = read_pose()
    if start is None:
        stop()
        print("lost the marker")
        return False
    while True:
        pose = read_pose()
        if pose is None:
            stop()
            print("lost the marker while driving")
            return False
        if pose[0] - start[0] >= del_x:
            stop()
            print("moved del_x = %.2f" % (pose[0] - start[0]))
            return True
        drive(DRIVE_SPEED, DRIVE_SPEED)


def main():
    try:
        pose = read_pose(5000)
        if pose is None:
            print("no pose from the vision system")
            return
        print("x = %.2f -> zone %s" % (pose[0], x_zone(pose[0])))
        (rotate_to(FACE_Y_THETA)
         and forward_until_y(TARGET_Y)
         and rotate_to(FACE_Y_THETA - pi / 2)       # right 90 degrees -> facing +x
         and forward_del_x(DEL_X))
        pose = read_pose()
        if pose:
            print("finished at x = %.2f y = %.2f -> zone %s" % (pose[0], pose[1], x_zone(pose[0])))
    finally:
        stop()


if __name__ == "__main__":
    main()