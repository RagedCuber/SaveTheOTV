# test_motors.py -- WHEELS OFF THE GROUND. Identifies which MDD3A channel is left/right and
# whether "forward" is really forward. Then set LEFT_MOTOR_CHANNEL / INVERT_LEFT / INVERT_RIGHT in config.py.
from time import sleep
from drivers import Drivetrain
import config as C

d = Drivetrain()
try:
    for ch in (1, 2):
        print("Channel %d FORWARD (+0.6) for 2 s -- note which wheel moves and which way" % ch)
        d.raw(ch, 0.6); sleep(2); d.raw(ch, 0); sleep(1)
        print("Channel %d REVERSE (-0.6) for 2 s" % ch)
        d.raw(ch, -0.6); sleep(2); d.raw(ch, 0); sleep(1)
    print("Now drive(0.6, 0.6) with current config: both wheels should roll FORWARD")
    d.drive(0.6, 0.6); sleep(2); d.stop(); sleep(1)
    print("drive(-0.5, 0.5): OTV should spin counter-clockwise (viewed from above)")
    d.drive(-0.5, 0.5); sleep(2)
finally:
    d.stop()
print("done")