# util.py -- tiny helpers (MicroPython-safe)
from math import pi
from time import ticks_ms
import config as C


def wrap_pi(a):
    while a > pi:
        a -= 2 * pi
    while a <= -pi:
        a += 2 * pi
    return a

def log(*args):
    if C.VERBOSE:
        print("[%6d]" % ticks_ms(), *args)