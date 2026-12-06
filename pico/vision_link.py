# vision_link.py -- Pico side of the Pico<->ESP32 UART link.
#
# Frame format (ASCII, one per line):   PAYLOAD*HH\n     HH = XOR of payload bytes, 2 hex digits
#   ESP32 -> Pico:  P,x,y,theta,visible     pose, ~20 Hz       (x,y in m; theta in rad; visible 0/1)
#                   A,KIND                  ack: mission KIND was handed to the vision system
#                   E,KIND,message          error from the ESP32
#   Pico -> ESP32:  M,KIND,VALUE            send a mission value (e.g. M,NUM_CANDLES,3 / M,TOPOGRAPHY,TOP_A)
#                   L,text                  Enes100.print (does not show during official demos)
from machine import UART, Pin
from time import ticks_ms, ticks_diff, sleep_ms
from math import sin, cos
import config as C
from util import wrap_pi, log


def _xor(text):
    c = 0
    for b in text.encode():
        c ^= b
    return "%02X" % c


class VisionLink:
    def __init__(self):
        self.uart = UART(C.UART_ID, baudrate=C.UART_BAUD,
                         tx=Pin(C.PIN_UART_TX), rx=Pin(C.PIN_UART_RX), rxbuf=512)
        self._buf = b""
        self.x = self.y = self.theta = -1.0
        self.visible = False
        self.last_pose_ms = None
        self.pose_frames = 0
        self.bad_frames = 0
        self.acks = set()

    # ---------- low level ----------
    def _send(self, payload):
        self.uart.write(("%s*%s\n" % (payload, _xor(payload))).encode())

    def poll(self):
        """Call often. Reads the UART and updates pose / acks."""
        n = self.uart.any()
        if n:
            self._buf += self.uart.read(n)
        while True:
            i = self._buf.find(b"\n")
            if i < 0:
                break
            line, self._buf = self._buf[:i].strip(), self._buf[i + 1:]
            self._handle(line)
        if len(self._buf) > 256:      # garbage with no newline
            self._buf = b""

    def _handle(self, line):
        try:
            txt = line.decode()
            payload, star, hh = txt.rpartition("*")
            if not star or _xor(payload) != hh.upper():
                self.bad_frames += 1
                return
            p = payload.split(",")
            if p[0] == "P":
                self.x, self.y, self.theta = float(p[1]), float(p[2]), float(p[3])
                self.visible = (p[4] == "1") and self.x >= 0
                self.last_pose_ms = ticks_ms()
                self.pose_frames += 1
            elif p[0] == "A":
                self.acks.add(p[1])
            elif p[0] == "E":
                log("ESP32 error:", payload)
        except Exception:
            self.bad_frames += 1

    # ---------- pose ----------
    def get_raw_pose(self):
        """Marker pose exactly as the vision system reports it, or None if unseen/stale."""
        if not self.visible or self.last_pose_ms is None:
            return None
        if ticks_diff(ticks_ms(), self.last_pose_ms) > C.POSE_STALE_MS:
            return None
        return (self.x, self.y, self.theta)

    def get_pose(self):
        """(x, y, theta) of the OTV *reference point* (marker offsets applied) or None."""
        raw = self.get_raw_pose()
        if raw is None:
            return None
        x, y, th = raw
        th = wrap_pi(th + C.MARKER_HEADING_OFFSET_RAD)
        f, l = C.REF_POINT_FORWARD_OF_MARKER_M, C.REF_POINT_LEFT_OF_MARKER_M
        return (x + f * cos(th) - l * sin(th),
                y + f * sin(th) + l * cos(th),
                th)

    def wait_for_link(self, timeout_s=60):
        """Blocks until pose frames start arriving from the ESP32 (it is connected to the vision system)."""
        t0 = ticks_ms()
        while self.pose_frames == 0:
            self.poll()
            if ticks_diff(ticks_ms(), t0) > timeout_s * 1000:
                return False
            sleep_ms(10)
        return True

    # ---------- outgoing ----------
    def send_mission(self, kind, value, timeout_s=3.0, retries=3):
        """Hands ONE final value to the ESP32, which forwards it to the vision system exactly once
        (the ESP32 ignores duplicates, so UART retries can never double-transmit)."""
        self.acks.discard(kind)
        for _ in range(retries):
            self._send("M,%s,%s" % (kind, value))
            t0 = ticks_ms()
            while ticks_diff(ticks_ms(), t0) < timeout_s * 1000:
                self.poll()
                if kind in self.acks:
                    return True
                sleep_ms(10)
        return False

    def print(self, text):
        self._send("L,%s" % text.replace("*", "").replace("\n", " "))