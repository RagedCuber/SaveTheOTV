# test_servo.py -- slow sweep. Start with the arm DISCONNECTED/unloaded the first time.
# Use it to find safe SERVO_MIN_DEG / SERVO_MAX_DEG / SERVO_REST_DEG for config.py.
from time import sleep
from drivers import Servo
import config as C

s = Servo()
try:
    for a in (C.SERVO_REST_DEG, 60, 120, C.SERVO_REST_DEG):
        print("moving to", a)
        s.move(a)
        sleep(1.5)
finally:
    s.detach()
print("done")