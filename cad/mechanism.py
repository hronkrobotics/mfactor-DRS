"""Frozen linkage dimensions (rounded to what you would actually cut) and the forward kinematics used by the CAD and checks."""
import json, os, sys
os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np
from scipy.optimize import brentq
from params import *

CYLINDER = "CHMC20-25"; C_ = CYL[CYLINDER]
P = flap_points(PIVOT_LOCAL, 0, PIVOT_LOCAL)[0]
_f = os.path.join(os.path.dirname(__file__), "linkage.json")
G = json.load(open(_f)) if os.path.exists(_f) else None


def pose(theta, g=None):
    """All pin positions with the flap at theta deg. Returns dict of points, rod length and crank angle."""
    g = g or G; O = np.array(g["O"]); D = flap_points(g["D_local"], theta, PIVOT_LOCAL)[0]
    d = D - O; L = np.hypot(*d); a = (g["r2"]**2 - g["link"]**2 + L**2) / (2 * L); h = np.sqrt(g["r2"]**2 - a**2)
    u = d / L; C = O + a * u + h * np.array([-u[1], u[0]])
    ph = np.degrees(np.arctan2(*(C - O)[::-1])); b = np.radians(ph + g["arm_angle"])
    B = O + g["r1"] * np.array([np.cos(b), np.sin(b)]); A = np.array(g["A"])
    return dict(O=O, A=A, B=B, C=C, D=D, P=P, rod=np.hypot(*(B - A)), phi=ph)


def theta_at(rod, g=None):
    return brentq(lambda t: pose(t, g)["rod"] - rod, FLAP_OPEN - 9, FLAP_CLOSED + 0.0)


def freeze():
    from linkage import solve_linkage, CACHE
    x = np.array(json.load(open(CACHE / "linkage_x.json"))[CYLINDER]); r = solve_linkage(x, C_)
    h = lambda v: [round(float(q) * 2) / 2 for q in np.atleast_1d(v)]
    g = dict(O=h(x[:2]), r2=h(x[2])[0], link=h(x[3])[0], D_local=h(x[4:6]), arm_angle=h(x[7])[0], r1=h(r["r1"])[0], A=[0, 0])
    B0 = pose(FLAP_CLOSED, g)["B"]; e = np.array([np.cos(np.radians(x[6])), np.sin(np.radians(x[6]))])
    g["A"] = [round(float(v), 1) for v in B0 - (pin_to_pin(C_) + 1.5) * e]
    json.dump(g, open(_f, "w"), indent=1); return g


if __name__ == "__main__":
    if "--freeze" in sys.argv: G = freeze()
    from linkage import M_MAX, M_MIN, SPR, TH, gaps
    print(json.dumps(G)); L0 = pin_to_pin(C_); c = pose(FLAP_CLOSED); to = theta_at(L0 + C_["stroke"])
    print(f"closed rod length {c['rod']:.2f} (cylinder bottoms at {L0:.0f}); fully extended {L0 + C_['stroke']:.0f} gives flap {to:.2f} deg; crank turns {pose(to)['phi'] - c['phi']:.1f} deg")
    ps = [pose(t) for t in TH]; l = np.array([p["rod"] for p in ps]); dl = -np.gradient(l, np.radians(TH), edge_order=2)
    push, pull = np.pi / 4 * 400 * PUMP_MPA, np.pi / 4 * 300 * PUMP_MPA; seal = SEAL_MPA * np.pi / 4 * 300
    F = (M_MAX * FRICTION + SPR) * 1000 / dl; close = (M_MIN + SPR) * 1000 / dl; spring = SPR * 1000 / dl
    print("flap  rod   needed-to-open  cylinder  |  closing push on the rod with no pressure: springs only, springs+air | seal drag", round(seal))
    for i in range(0, 27, 4): print(f"{TH[i]:5.1f} {l[i]:6.1f} {F[i]:8.0f} N {push:8.0f} N  | {spring[i]:6.0f} N {close[i]:6.0f} N")
    print(f"opening margin {push / F.max():.2f}x at {V_KMH:.0f} km/h; springs alone beat seal drag by {spring.min() / seal:.2f}x; retract pull available {pull:.0f} N")
    r = dict(O=c["O"], A=c["A"], B=np.array([p["B"] for p in ps]), C=np.array([p["C"] for p in ps]), D=np.array([p["D"] for p in ps]))
    print("clearances mm:", {k: round(float(v), 1) for k, v in gaps(r, C_).items()})
    print("pins closed:", {k: np.round(v, 1).tolist() for k, v in c.items() if k in "OABCDP"}); print("pins open:  ", {k: np.round(v, 1).tolist() for k, v in pose(to).items() if k in "OABCDP"})
    rng = np.random.default_rng(1); a0, a1 = [], []
    for _ in range(400):
        q = {k: (np.array(v) + rng.uniform(-.15, .15, 2)).tolist() if isinstance(v, list) else (v + rng.uniform(-.15, .15) if k != "arm_angle" else v + rng.uniform(-.3, .3)) for k, v in G.items()}
        try: a1.append(theta_at(L0 + 25, q)); a0.append(pose(FLAP_CLOSED, q)["rod"] - L0)
        except ValueError: pass
    print(f"400 builds with +-0.15 mm holes: open angle {min(a1):.1f} to {max(a1):.1f} deg, spare travel at closed {min(a0):.1f} to {max(a0):.1f} mm (n={len(a1)})")
