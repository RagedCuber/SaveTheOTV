# test_link_diag.py -- step-by-step diagnosis of the ESP32 <-> Pico UART link.
# Run with MicroPico "Run current file on Pico". Stop main.py first (Ctrl+C).
#
# MODE:
#   "AUTO"     listen -> verdict -> ping test (Pico->ESP32->Pico) -> live monitor   (start here)
#   "LISTEN"   listen + verdict only
#   "PING"     round-trip test only (proves the Pico -> ESP32 direction)
#   "MONITOR"  live one-line-per-second status forever
#   "LOOPBACK" self-test of the Pico's own UART: UNPLUG the ESP32 wires from GP0 and GP1,
#              jumper GP0 to GP1 with one wire, then run. Proves the Pico side works.
from machine import UART, Pin
from time import ticks_ms, ticks_diff, sleep_ms
import config as C

MODE = "AUTO"
LISTEN_SECONDS = 6
PING_COUNT = 5


def xor(text):
    c = 0
    for b in text.encode():
        c ^= b
    return "%02X" % c


def make_uart():
    return UART(C.UART_ID, baudrate=C.UART_BAUD,
                tx=Pin(C.PIN_UART_TX), rx=Pin(C.PIN_UART_RX), rxbuf=1024)


def send(uart, payload):
    uart.write(("%s*%s\n" % (payload, xor(payload))).encode())


class Reader:
    """Reads the UART and keeps detailed counters so failures can be told apart."""

    def __init__(self, uart):
        self.uart = uart
        self.buf = b""
        self.bytes = 0
        self.lines = 0
        self.good = 0
        self.bad = 0
        self.nonascii = 0
        self.overflow = 0
        self.kinds = {}
        self.last_bad = None
        self.pose = None          # (x, y, theta)
        self.visible_frames = 0
        self.status = None        # last "S,..." text from the ESP32
        self.acks = set()
        self.last_good_ms = None

    def poll(self):
        n = self.uart.any()
        if n:
            data = self.uart.read(n)
            if data:
                self.bytes += len(data)
                for b in data:
                    if b > 127 or (b < 32 and b not in (10, 13)):
                        self.nonascii += 1
                self.buf += data
        while True:
            i = self.buf.find(b"\n")
            if i < 0:
                break
            line, self.buf = self.buf[:i].strip(), self.buf[i + 1:]
            if line:
                self.lines += 1
                self._check(line)
        if len(self.buf) > 512:
            self.buf = b""
            self.overflow += 1

    def _check(self, line):
        try:
            txt = line.decode()
            payload, star, hh = txt.rpartition("*")
            if not star or xor(payload) != hh.upper():
                raise ValueError("checksum")
            p = payload.split(",")
        except Exception:
            self.bad += 1
            self.last_bad = line[:60]
            return
        self.good += 1
        self.last_good_ms = ticks_ms()
        k = p[0]
        self.kinds[k] = self.kinds.get(k, 0) + 1
        try:
            if k == "P":
                self.pose = (float(p[1]), float(p[2]), float(p[3]))
                if p[4] == "1" and self.pose[0] >= 0:
                    self.visible_frames += 1
            elif k == "S":
                self.status = ",".join(p[1:])
            elif k == "A":
                self.acks.add(p[1])
        except Exception:
            pass


def verdict(r, seconds):
    out = []
    if r.bytes == 0:
        out.append("FAIL: ZERO bytes arrived on Pico GP%d in %d s." % (C.PIN_UART_RX, seconds))
        out.append("  The ESP32 is not transmitting, or its signal is not reaching GP%d. Check, in order:" % C.PIN_UART_RX)
        out.append("  1. ESP32 is powered AND running. Look at ITS console: is it stuck on 'connecting to vision")
        out.append("     system...'? Enes100.begin() blocks until Wi-Fi connects and no pose frames are sent before that.")
        out.append("     To test only the wires, run esp32/uart_test.py on the ESP32 (no Wi-Fi needed).")
        out.append("  2. ESP32 GPIO17 (TX2) -> Pico GP1 (RX). Pico GP0 (TX) -> ESP32 GPIO16 (RX2). TX goes to RX.")
        out.append("  3. Grounds tied together (ESP32 GND <-> Pico GND).")
        out.append("  4. Wire on the right header pin (ESP32 GPIO17/TX2, NOT the board's TX/RX pins, which go to the USB chip).")
        out.append("  5. Pico GP1 really is physical pin 2 (UART0 RX). Run MODE='LOOPBACK' to verify the Pico side.")
    elif r.lines == 0:
        out.append("FAIL: %d bytes arrived but no complete line (no newline)." % r.bytes)
        out.append("  Likely a baud-rate mismatch (both sides must be %d) or a floating/noisy wire." % C.UART_BAUD)
    elif r.good == 0:
        out.append("FAIL: %d lines arrived but ALL %d failed the checksum." % (r.lines, r.bad))
        out.append("  last bad line: %r" % (r.last_bad,))
        out.append("  non-ASCII bytes seen: %d of %d" % (r.nonascii, r.bytes))
        out.append("  Mostly garbage characters -> baud mismatch, missing common GND, or very noisy wiring.")
        out.append("  Readable text but bad checksum -> the ESP32 is running a different main.py than expected.")
    else:
        out.append("OK: %d valid frames, %d bad (%s)." % (r.good, r.bad, r.kinds))
        if r.status:
            out.append("  ESP32 status: %s" % r.status)
        if r.kinds.get("P", 0) == 0:
            out.append("WARN: valid frames but no pose ('P') frames. ESP32 is alive but not sending pose yet")
            out.append("  (still connecting to the vision system, or running uart_test.py without pose).")
        elif r.visible_frames == 0:
            out.append("LINK OK, but the marker is NOT visible to the vision system.")
            out.append("  Check ARUCO_ID in esp32/main.py matches your marker, marker is flat/unobstructed in the arena,")
            out.append("  and your team shows up on the vision system page. Pose is x=-1 when unseen.")
        else:
            out.append("LINK OK and marker visible. Last pose x=%.3f y=%.3f theta=%.3f" % r.pose)
        if r.lines and r.bad / r.lines > 0.05:
            out.append("WARN: %d%% of lines had bad checksums -> noisy link. Shorten/twist wires, keep them away"
                       " from motor leads, check grounds." % (100 * r.bad // r.lines))
    return out


def listen(r, seconds):
    print("Listening on GP%d for %d s ..." % (C.PIN_UART_RX, seconds))
    t0 = ticks_ms()
    while ticks_diff(ticks_ms(), t0) < seconds * 1000:
        r.poll()
        sleep_ms(5)
    for line in verdict(r, seconds):
        print(line)


def ping(r, count):
    print("Ping test: Pico -> ESP32 -> Pico (%d tries)" % count)
    ok = 0
    for i in range(count):
        tag = "T%d" % i
        r.acks.discard(tag)
        send(r.uart, "T,%d" % i)
        t0 = ticks_ms()
        while ticks_diff(ticks_ms(), t0) < 500 and tag not in r.acks:
            r.poll()
            sleep_ms(5)
        got = tag in r.acks
        ok += got
        print("  ping %d: %s" % (i, "reply" if got else "NO REPLY"))
    if ok == count:
        print("PING OK: both directions work.")
    elif ok == 0:
        print("PING FAIL: ESP32 -> Pico works but Pico -> ESP32 does not. Check Pico GP%d (TX) -> ESP32 GPIO16 (RX2),"
              " and that the ESP32 is running a main.py/uart_test.py that answers 'T' frames." % C.PIN_UART_TX)
    else:
        print("PING FLAKY: %d/%d replies -> noisy Pico->ESP32 wire." % (ok, count))


def monitor(r):
    print("Live monitor (Ctrl+C to stop). Columns: bytes/s good/s bad total  vis  pose  esp-status")
    last_t = ticks_ms()
    last = (r.bytes, r.good)
    while True:
        r.poll()
        now = ticks_ms()
        if ticks_diff(now, last_t) >= 1000:
            dt = ticks_diff(now, last_t) / 1000
            print("%5d B/s %4d ok/s  bad=%d  vis=%s  pose=%s  esp=%s" % (
                (r.bytes - last[0]) / dt, (r.good - last[1]) / dt, r.bad,
                "yes" if r.pose and r.pose[0] >= 0 else "NO",
                None if r.pose is None else "(%.2f, %.2f, %.2f)" % r.pose, r.status))
            if r.last_good_ms is None or ticks_diff(now, r.last_good_ms) > 2000:
                print("  !! no valid frame for 2+ s")
            last_t = now
            last = (r.bytes, r.good)
        sleep_ms(5)


def loopback():
    print("LOOPBACK: GP%d must be jumpered to GP%d and the ESP32 wires removed." % (C.PIN_UART_TX, C.PIN_UART_RX))
    uart = make_uart()
    r = Reader(uart)
    for i in range(20):
        send(uart, "T,%d" % i)
        sleep_ms(20)
        r.poll()
    sleep_ms(100)
    r.poll()
    got = r.kinds.get("T", 0)
    if got == 20 and r.bad == 0:
        print("LOOPBACK PASS: 20/20 frames. The Pico UART and pins are fine; the problem is the ESP32 or its wiring.")
    else:
        print("LOOPBACK FAIL: %d/20 frames (%d bad, %d bytes)." % (got, r.bad, r.bytes))
        print("  Jumper missing/on wrong pins, or UART_ID/PIN_UART_* in config.py don't match GP0/GP1.")


def main():
    if MODE == "LOOPBACK":
        loopback()
        return
    r = Reader(make_uart())
    if MODE in ("AUTO", "LISTEN"):
        listen(r, LISTEN_SECONDS)
        if MODE == "LISTEN":
            return
    if MODE in ("AUTO", "PING"):
        if r.good > 0 or MODE == "PING":
            ping(r, PING_COUNT)
        else:
            print("Skipping ping test (nothing valid received yet). Staying in monitor in case the ESP32 connects late.")
        if MODE == "PING":
            return
    monitor(r)


main()