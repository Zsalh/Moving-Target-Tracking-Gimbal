"""Small 3x3 rotation helpers in plain Python (faster than NumPy for one tiny matrix at a time).

A matrix is a tuple of three row tuples. Each R maps a vector from a rotated frame into the
frame it hangs off, e.g. R_base maps base-frame vectors into the world frame.
"""

from math import atan2, cos, hypot, sin


def rx(a):
    c, s = cos(a), sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def ry(a):
    c, s = cos(a), sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def rz(a):
    c, s = cos(a), sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def apply(r, v):
    return tuple(r[i][0] * v[0] + r[i][1] * v[1] + r[i][2] * v[2] for i in range(3))


def transpose(r):
    return tuple(tuple(r[j][i] for j in range(3)) for i in range(3))


def euler321(roll, pitch, yaw):
    """Body-to-world rotation for yaw, then pitch, then roll (the usual aerospace order)."""
    return mul(rz(yaw), mul(ry(pitch), rx(roll)))


def az_el(v):
    """Azimuth (from north, positive toward east) and elevation (positive up) of an NED vector."""
    return atan2(v[1], v[0]), atan2(-v[2], hypot(v[0], v[1]))
