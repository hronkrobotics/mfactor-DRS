"""One place for every design number. Side view uses s = distance rearward (kit X is forward, so s = -X) and z = up, mm."""
import numpy as np
from airfoil import section, place

# ---- aero layout -------------------------------------------------------------------------------------------
MAIN = dict(chord=245.0, camber=0.075, pos=0.40, thick=0.130, te=2.4)
FLAP = dict(chord=125.0, camber=0.055, pos=0.40, thick=0.145, te=2.0)
MAIN_LE, MAIN_AOA = np.array([4000.0, 1150.0]), 7.0
FLAP_CLOSED, FLAP_OPEN = 38.0, 12.0     # flap angle to the road, deg. Open stops at 12: flatter than ~5 the air holds it open
SLOT, OVERLAP = 10.0, 6.0               # main trailing edge to flap nose, mm
HALF_SPAN = 750.0
NECK_Y = 300.0                          # swan necks at y = +-300: a quarter of the span in from each end

# ---- hydraulics: SMC CHM round 3.5 MPa cylinder (catalogue p.45-52), 1994-2004 Mustang top pump (300-325 psi) ----
CYL = {
    "CHMC20-25": dict(bore=20, rod=10, stroke=25, od=30, z=136, thread=18, fork=32, cx=16, cd=10),
    "CHMC20-50": dict(bore=20, rod=10, stroke=50, od=30, z=136, thread=18, fork=32, cx=16, cd=10),
    "CHMC25-25": dict(bore=25, rod=12, stroke=25, od=32, z=142, thread=22, fork=40, cx=16, cd=10),
    "CHMC25-50": dict(bore=25, rod=12, stroke=50, od=32, z=142, thread=22, fork=40, cx=16, cd=10),
}
PUMP_MPA = 2.0                          # 290 psi, just under the 300-325 psi the pump is sold at
FORK_IN = 10.5                          # rod thread screwed into the fork: SMC gives 15.5 mm of usable thread, less the 5 mm lock nut

# ---- loads -------------------------------------------------------------------------------------------------
V_KMH = 230.0                           # about the car's top speed
Q = 0.5 * 1.2 * (V_KMH / 3.6) ** 2      # Pa
FRICTION = 1.25


def pin_to_pin(c):
    """Retracted distance from the rear clevis pin to the fork pin, mm. (z = rod tip to clevis pin at zero stroke)"""
    return c["z"] + c["stroke"] - FORK_IN + c["fork"]


def main_outline(n=60):
    return place(section(**MAIN, n=n), MAIN_LE, MAIN_AOA)


def flap_local(n=50):
    return section(**FLAP, n=n)


def rot(deg):
    a = np.radians(deg); return np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])   # row vectors, CCW


MAIN_TE = place(np.array([[MAIN["chord"], 0.0]]), MAIN_LE, MAIN_AOA)[0]


def flap_le_closed():
    """Flap nose position that leaves SLOT mm between the main trailing edge and the closed flap."""
    out = flap_local() @ rot(FLAP_CLOSED)
    lo, hi = 0.0, 60.0
    te = MAIN_TE + np.array([0, MAIN["te"] / 2])
    for _ in range(40):
        g = (lo + hi) / 2
        le = MAIN_TE + np.array([-OVERLAP, g])
        d = np.hypot(*(out + le - te).T).min()
        lo, hi = (g, hi) if d < SLOT else (lo, g)
    return MAIN_TE + np.array([-OVERLAP, g])


FLAP_LE = flap_le_closed()


def flap_points(p_local, theta, pivot_local):
    """Flap-frame points in the car frame when the flap is at `theta` deg, turning about its pivot."""
    piv = np.asarray(pivot_local) @ rot(FLAP_CLOSED) + FLAP_LE
    return (np.atleast_2d(p_local) - pivot_local) @ rot(theta) + piv
PIVOT_LOCAL = np.array([90.0, 21.0])    # flap pivot in the flap frame: 72% chord, above the pressure side
SPRING_NM = (2.9, 5.5)                  # closing torque from the two torsion springs per neck, flap closed / open
SEAL_MPA = 0.3                          # SMC minimum operating pressure = what it takes to move the cylinder at all
