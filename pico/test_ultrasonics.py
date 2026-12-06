# test_ultrasonics.py -- prints front/right/left distances (m). Wave a hand/board in front of each.
from time import sleep_ms
from drivers import Ultrasonics

s = Ultrasonics()
while True:
    f, r, l = s.read()
    print("front %.3f   right %.3f   left %.3f" % (f, r, l))
    sleep_ms(100)