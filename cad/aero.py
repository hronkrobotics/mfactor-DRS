"""Lift and flap hinge moment through the whole flap sweep, from the 2D panel method (inviscid, so on the high side)."""
import numpy as np
from params import *
from panel import solve, loads


def sweep(pivot_local, thetas, alphas=(0.0, -5.0, -10.0)):
    """Rows: theta, alpha, cl_total, cl_main, cl_flap (all downforce +, on total chord), hinge moment N.m per metre span
    (+ = air pushes the flap closed), flap centre of pressure (fraction of flap chord)."""
    c = MAIN["chord"] + FLAP["chord"]; rows = []
    m = main_outline(50); fl = flap_local(44)
    piv = np.asarray(pivot_local) @ rot(FLAP_CLOSED) + FLAP_LE
    for th in thetas:
        f = flap_points(fl, th, pivot_local)
        for al in alphas:
            r = solve([m, f], np.radians(al))
            fm, _ = loads(r[0], MAIN_LE); ff, mo = loads(r[1], piv)
            n = np.array([np.sin(np.radians(th)), -np.cos(np.radians(th))]); N = ff @ n
            arm = mo / N if abs(N) > 1e-6 else np.nan
            # moment is counter-clockwise +, and closing the flap is counter-clockwise (nose down, tail up)
            rows.append((th, al, -(fm[1] + ff[1]) / c, -fm[1] / c, -ff[1] / c, mo * Q * 1e-6, (pivot_local[0] - arm) / FLAP["chord"]))
    return np.array(rows)


if __name__ == "__main__":
    print("dynamic pressure at %.0f km/h: %.0f Pa" % (V_KMH, Q))
    for xp, yp in ((0.60, 24), (0.68, 24), (0.75, 24)):
        p = np.array([xp * FLAP["chord"], yp])
        r = sweep(p, (38, 30, 20, 10, 2))
        print("pivot at %.2f chord, %.0f mm up" % (xp, yp))
        for q in r: print("  flap %4.0f  flow %4.0f  cl %5.2f (main %5.2f flap %5.2f)  hinge %7.2f N.m/m  cp %.2f" % tuple(q))
