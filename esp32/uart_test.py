# esp32/uart_test.py -- tests the Pico<->ESP32 wires WITHOUT Wi-Fi or the enes100 library.
# Run it with MicroPico "Run current file" (stop the ESP32's autorunning main.py first: Ctrl+C).
# It sends a fake pose (x sweeps back and forth, marker "visible") 20x/s, answers the Pico's 'T' pings,
# and prints what it receives. Then run pico/test_link_diag.py on the Pico.
from machine import UART, Pin
from time import ticks_ms, ticks_diff, sleep_ms
from math import sin

UART_ID, TX_PIN, RX_PIN, BAUD = 2, 17, 16, 115200   # UART2: TX2=GPIO17, RX2=GPIO16


def xor(text):
    c = 0
    for b in text.encode():
        c ^= b
    return "%02X" % c


uart = UART(UART_ID, baudrate=BAUD, tx=Pin(TX_PIN), rx=Pin(RX_PIN), rxbuf=512)


def send(payload):
    uart.write(("%s*%s\n" % (payload, xor(payload))).encode())


send("S,UART_TEST")
print("uart_test running: TX=GPIO%d RX=GPIO%d %d baud" % (TX_PIN, RX_PIN, BAUD))
buf = b""
rx_bytes = rx_lines = tx_frames = 0
t_pose = t_print = ticks_ms()
while True:
    n = uart.any()
    if n:
        data = uart.read(n)
        rx_bytes += len(data)
        buf += data
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            line = line.strip()
            if not line:
                continue
            rx_lines += 1
            try:
                payload, _, hh = line.decode().rpartition("*")
                ok = xor(payload) == hh.upper()
                p = payload.split(",")
                print("from Pico:", payload, "(checksum ok)" if ok else "(BAD checksum)")
                if ok and p[0] == "T":
                    send("A,T%s" % p[1])
            except Exception:
                print("from Pico: unreadable", line)
        if len(buf) > 256:
            buf = b""
    now = ticks_ms()
    if ticks_diff(now, t_pose) >= 50:
        t_pose = now
        send("P,%.4f,%.4f,%.4f,1" % (2.0 + sin(now / 1000), 1.0, 0.0))
        tx_frames += 1
    if ticks_diff(now, t_print) >= 2000:
        t_print = now
        print("sent %d pose frames; received %d bytes / %d lines from Pico" % (tx_frames, rx_bytes, rx_lines))
    sleep_ms(2)