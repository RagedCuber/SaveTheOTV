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


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def sign(v):
    return 1 if v >= 0 else -1


def median(vals):
    s = sorted(vals)
    return s[len(s) // 2]


def log(*args):
    if C.VERBOSE:
        print("[%6d]" % ticks_ms(), *args)