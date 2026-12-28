"""Inverted (downforce) NACA 4-digit sections with a printable blunt trailing edge.

Local frame: x from leading edge (0) to trailing edge (chord), +y = up on the car = pressure side of a downforce wing.
"""
import numpy as np


def section(chord, camber, pos, thick, te=2.4, n=60):
    """Closed outline: trailing edge -> pressure (upper) side -> leading edge -> suction (lower) side. Returns (m, 2)."""
    b = np.linspace(0, np.pi, n)
    x = 0.5 * (1 - np.cos(b))
    yt = 5 * thick * (0.2969 * np.sqrt(x) - 0.1260 * x - 0.3516 * x**2 + 0.2843 * x**3 - 0.1015 * x**4)
    yt = yt + x * (te / chord / 2 - yt[-1])
    yc = np.where(x < pos, camber / pos**2 * (2 * pos * x - x**2), camber / (1 - pos)**2 * ((1 - 2 * pos) + 2 * pos * x - x**2))
    dy = np.where(x < pos, 2 * camber / pos**2 * (pos - x), 2 * camber / (1 - pos)**2 * (pos - x))
    th = np.arctan(dy)
    up = np.c_[x - yt * np.sin(th), yc + yt * np.cos(th)]
    lo = np.c_[x + yt * np.sin(th), yc - yt * np.cos(th)]
    # flip about the chord line: the car's wing is upside down
    top = lo * [1, -1]; bot = up * [1, -1]
    return np.vstack([top[::-1], bot[1:]]) * chord


def camber_line(chord, camber, pos, x):
    x = np.asarray(x, float) / chord
    yc = np.where(x < pos, camber / pos**2 * (2 * pos * x - x**2), camber / (1 - pos)**2 * ((1 - 2 * pos) + 2 * pos * x - x**2))
    return -yc * chord


def place(p, le, aoa_deg):
    """Rotate about the leading edge (positive = trailing edge up, more downforce) and move to le = (s, z)."""
    a = np.radians(aoa_deg); c, s = np.cos(a), np.sin(a)
    return np.asarray(p) @ np.array([[c, s], [-s, c]]) + np.asarray(le)
