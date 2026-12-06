# all hardware manipulation tools/functions
from machine import Pin, PWM
from time import ticks_us, ticks_diff, ticks_ms, sleep_us, sleep_ms
import config as C
from util import clamp, median


class Drivetrain:
    """Two motors on a Cytron MDD3A in dual-PWM mode. Speeds are -1..+1 (forward positive)."""

    def __init__(self):
        self._pwm = {}
        for ch, (pa, pb) in ((1, (C.PIN_M1A, C.PIN_M1B)), (2, (C.PIN_M2A, C.PIN_M2B))):
            a, b = PWM(Pin(pa)), PWM(Pin(pb))
            a.freq(C.MOTOR_PWM_HZ)
            b.freq(C.MOTOR_PWM_HZ)
            a.duty_u16(0)
            b.duty_u16(0)
            self._pwm[ch] = (a, b)
        self._left = C.LEFT_MOTOR_CHANNEL
        self._right = 2 if self._left == 1 else 1

    def _shape(self, s):
        s = clamp(s, -1.0, 1.0)
        if abs(s) < 0.01:
            return 0.0
        m = C.MOTOR_MIN_DUTY
        mag = m + (1.0 - m) * abs(s)
        return mag if s > 0 else -mag

    def raw(self, channel, speed):
        """Drive one MDD3A channel directly (no inversion). Used by test_motors.py."""
        a, b = self._pwm[channel]
        s = self._shape(speed)
        duty = int(abs(s) * 65535)
        if s > 0:
            a.duty_u16(duty)
            b.duty_u16(0)
        elif s < 0:
            a.duty_u16(0)
            b.duty_u16(duty)
        else:
            a.duty_u16(0)
            b.duty_u16(0)

    def drive(self, left, right):
        if C.INVERT_LEFT:
            left = -left
        if C.INVERT_RIGHT:
            right = -right
        self.raw(self._left, left)
        self.raw(self._right, right)

    def stop(self):
        self.raw(1, 0)
        self.raw(2, 0)


class Servo:
    """DS3218 on one PWM pin. Angles in degrees, clamped to the software limits in config."""

    def __init__(self):
        self.pwm = PWM(Pin(C.PIN_SERVO))
        self.pwm.freq(C.SERVO_PWM_HZ)
        self.angle = None

    def write(self, deg):
        deg = clamp(deg, C.SERVO_MIN_DEG, C.SERVO_MAX_DEG)
        us = C.SERVO_MIN_US + (deg / C.SERVO_RANGE_DEG) * (C.SERVO_MAX_US - C.SERVO_MIN_US)
        period_us = 1000000 // C.SERVO_PWM_HZ
        self.pwm.duty_u16(int(us * 65535 / period_us))
        self.angle = deg

    def move(self, deg, step=None, delay_ms=None):
        """Slow move so a heavy arm doesn't slam the supply."""
        step = step or C.SERVO_STEP_DEG
        delay_ms = C.SERVO_STEP_DELAY_MS if delay_ms is None else delay_ms
        deg = clamp(deg, C.SERVO_MIN_DEG, C.SERVO_MAX_DEG)
        if self.angle is None:
            self.write(deg)
            return
        cur = self.angle
        while abs(deg - cur) > step:
            cur += step if deg > cur else -step
            self.write(cur)
            sleep_ms(delay_ms)
        self.write(deg)

    def detach(self):
        self.pwm.duty_u16(0)


class Ultrasonics:
    """Three HC-SR04P sharing ONE trigger. All three ping at the same instant and the echoes
    are timed together by polling. Distances are metres from the OTV edge (offsets applied)."""

    NAMES = ("front", "right", "left")

    def __init__(self):
        self.trig = Pin(C.PIN_US_TRIG, Pin.OUT, value=0)
        self.echo = (Pin(C.PIN_US_ECHO_FRONT, Pin.IN),
                     Pin(C.PIN_US_ECHO_RIGHT, Pin.IN),
                     Pin(C.PIN_US_ECHO_LEFT, Pin.IN))
        self._offset = (C.US_OFFSET_FRONT_M, C.US_OFFSET_RIGHT_M, C.US_OFFSET_LEFT_M)
        self._hist = [[C.US_MAX_RANGE_M] for _ in range(3)]
        self._last_ping = ticks_ms() - C.US_PING_PERIOD_MS
        self.last = (C.US_MAX_RANGE_M,) * 3

    def _ping_once(self):
        self.trig.value(0)
        sleep_us(2)
        self.trig.value(1)
        sleep_us(10)
        self.trig.value(0)
        t0 = ticks_us()
        state = [0, 0, 0]       # 0 waiting for rise, 1 waiting for fall, 2 done
        rise = [0, 0, 0]
        fall = [0, 0, 0]
        pins = self.echo
        while True:
            now = ticks_us()
            if ticks_diff(now, t0) > C.US_TIMEOUT_US:
                break
            pending = False
            for i in range(3):
                s = state[i]
                if s == 2:
                    continue
                pending = True
                v = pins[i].value()
                if s == 0:
                    if v:
                        rise[i] = now
                        state[i] = 1
                elif not v:
                    fall[i] = now
                    state[i] = 2
            if not pending:
                break
        out = []
        for i in range(3):
            if state[i] == 2:
                d = ticks_diff(fall[i], rise[i]) * C.US_SPEED_OF_SOUND_M_S / 2e6
                d = min(d, C.US_MAX_RANGE_M)
            else:
                d = C.US_MAX_RANGE_M      # no echo = nothing in range
            out.append(max(0.0, d - self._offset[i]))
        return out

    def read(self, block=True):
        """Returns (front, right, left) in metres, median-filtered.
        block=False returns the cached value if the last ping was < US_PING_PERIOD_MS ago."""
        wait = C.US_PING_PERIOD_MS - ticks_diff(ticks_ms(), self._last_ping)
        if wait > 0:
            if not block:
                return self.last
            sleep_ms(wait)
        raw = self._ping_once()
        self._last_ping = ticks_ms()
        res = []
        for i in range(3):
            h = self._hist[i]
            h.append(raw[i])
            if len(h) > C.US_FILTER_SAMPLES:
                h.pop(0)
            res.append(median(h))
        self.last = tuple(res)
        return self.last

    def front(self, block=True):
        return self.read(block)[0]