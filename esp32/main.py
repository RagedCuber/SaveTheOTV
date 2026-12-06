# esp32/main.py: talk to the vision system over Wi-Fi and
# relay with the Pico over UART. No mav/mission logic.
#
# Wiring updates:  ESP32 GPIO17 (U1TXD) -> Pico GP1 (RX)      ESP32 GPIO18 (U1RXD) <- Pico GP0 (TX)     GND <-> GND (tbd..)
from enes100 import Enes100
from machine import UART, Pin
from time import ticks_ms, ticks_diff, sleep_ms

# ---------------- EDIT THESE ----------------
TEAM_NAME = "YourTeamName"   # shows in the vision system
ARUCO_ID  = 10               # CHANGE: your marker ID (4x4 dictionary; 0-5 are not allowed)
ROOM_NUM  = 1116             # 1116, 1120 or 1201
TEAM_TYPE = "FIRE"
UART_ID, TX_PIN, RX_PIN, BAUD = 1, 17, 18, 115200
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
    except Exception as e:
        send("E,parse,%s" % str(e).replace(",", ";").replace("*", "")[:40])


sent = {}
buf = b""

print("connecting to vision system...")
Enes100.begin(TEAM_NAME, TEAM_TYPE, ARUCO_ID, ROOM_NUM)    # blocks until connected
print("connected")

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