"""How far can the trunk open before the wing reaches the rear glass or roof? The hinge axis is not in the car model, so try a range."""
import numpy as np
from parts import FRONT, flap_sec, main_sec, P, FLAP_OPEN
from params import *

GLASS = np.array([(3000, 1296), (3040, 1285), (3655, 1000)], float)          # roof tail edge to the lid's front edge, centre of the car
pts = np.vstack([np.array(FRONT) + [-9, 9], main_sec(0), flap_sec(0), [(4338, 1304), (3972, 1128)]])


def clearance(h, deg):
    a = np.radians(deg); d = pts - h; q = np.c_[d[:, 0] * np.cos(a) - d[:, 1] * np.sin(a), d[:, 0] * np.sin(a) + d[:, 1] * np.cos(a)] + h
    z = np.interp(q[:, 0], *GLASS.T, left=1300, right=-1e3); return (q[:, 1] - z).min()


if __name__ == "__main__":
    for h in ((3560, 900), (3600, 940), (3640, 960), (3660, 990)):
        ok = [t for t in range(0, 101) if clearance(np.array(h, float), t) > 15]
        first = next((t for t in range(101) if t not in ok), None)
        print("hinge at", h, "| opens to", first if first is not None else ">100", "deg before the wing is within 15 mm of the glass or roof line")
