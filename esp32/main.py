# esp32/main.py -- ACEBOTT ESP32 Max V1.0 (classic ESP32-WROOM-32): the ONLY job is to talk to the ENES100 vision system over Wi-Fi and
# relay with the Pico over UART. No navigation or mission logic lives here.
#
# Wiring (UART2):  ESP32 GPIO17 (TX2) -> Pico GP1 (RX)      ESP32 GPIO16 (RX2) <- Pico GP0 (TX)     GND <-> GND
# Do NOT use the board's TX/RX (GPIO1/GPIO3) pins: they go to the USB chip / REPL.
from enes100 import Enes100
from machine import UART, Pin
from time import ticks_ms, ticks_diff, sleep_ms

# ---------------- EDIT THESE ----------------
TEAM_NAME = "FireLordOzai"   # shows in the vision system
ARUCO_ID  = 132               # CHANGE: your marker ID (4x4 dictionary; 0-5 are not allowed)
ROOM_NUM  = 1120             # 1116, 1120 or 1201
TEAM_TYPE = "FIRE"
UART_ID, TX_PIN, RX_PIN, BAUD = 2, 17, 16, 115200
POSE_PERIOD_MS = 50          # 20 Hz
# --------------------------------------------

INT_KINDS = ("NUM_CANDLES",)          # mission values that must be sent as int, not str


def xor(text):
    c = 0
    for b in text.encode():
        c ^= b
    return "%02X" % c


uart = UART(UART_ID, baudrate=BAUD, tx=Pin(TX_PIN), rx=Pin(RX_PIN), rxbuf=512)


def send(payload):
    uart.write(("%s*%s\n" % (payload, xor(payload))).encode())


def handle(line):
    try:
        txt = line.decode()
        payload, star, hh = txt.rpartition("*")
        if not star or xor(payload) != hh.upper():
            return
        p = payload.split(",", 2)
        if p[0] == "M":
            kind, value = p[1], p[2]
            if kind in sent:                       # duplicate from a UART retry: ack only, NEVER re-transmit
                send("A,%s" % kind)
                return
            try:
                Enes100.mission(kind, int(value) if kind in INT_KINDS else value)
                sent[kind] = value
                send("A,%s" % kind)
            except Exception as e:
                send("E,%s,%s" % (kind, str(e).replace(",", ";").replace("*", "")[:40]))
        elif p[0] == "L":
            Enes100.print(p[1])
        elif p[0] == "T":                          # link test ping from pico/test_link_diag.py
            send("A,T%s" % p[1])
    except Exception as e:
        send("E,parse,%s" % str(e).replace(",", ";").replace("*", "")[:40])


sent = {}
buf = b""

send("S,BOOT")
print("connecting to vision system... (no pose frames are sent until this finishes)")
Enes100.begin(TEAM_NAME, TEAM_TYPE, ARUCO_ID, ROOM_NUM)    # blocks until connected
print("connected")
send("S,CONNECTED")

last = ticks_ms()
while True:
    n = uart.any()
    if n:
        buf += uart.read(n)
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            handle(line.strip())
        if len(buf) > 256:
            buf = b""
    if ticks_diff(ticks_ms(), last) >= POSE_PERIOD_MS:
        last = ticks_ms()
        vis = Enes100.isVisible()
        send("P,%.4f,%.4f,%.4f,%d" % (Enes100.getX(), Enes100.getY(), Enes100.getTheta(), 1 if vis else 0))
    sleep_ms(2)