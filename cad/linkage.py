"""Size the DRS linkage: cylinder -> C-crank -> short link -> flap, pivoting at the tail of the swan neck (the sketch's layout).

The crank and link are almost in line when the flap is closed (over-centre), so air load on the closed flap goes into the
pins and the stop instead of the cylinder. Everything is solved in the side view, per swan neck.
"""
import json, os, sys
os.environ.setdefault("OMP_NUM_THREADS", "1"); os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")   # one worker per core, no nested threads
from pathlib import Path
import numpy as np
from scipy.optimize import differential_evolution
from params import *
from aero import sweep

CACHE = Path(__file__).parent / "cache"; CACHE.mkdir(exist_ok=True)
TH = np.linspace(FLAP_CLOSED, FLAP_OPEN, 27)
MAIN_PTS, FL = main_outline(16), flap_local(14)
SPACE = 1.5                              # cylinder travel left unused at the closed end, so the flap stop sets closed


def hinge_table():
    p = CACHE / "hinge.json"; key = [*PIVOT_LOCAL, FLAP_CLOSED, FLAP_OPEN, *FLAP_LE, V_KMH]
    if p.exists():
        d = json.loads(p.read_text())
        if np.allclose(d["key"], key): return np.array(d["rows"])
    r = sweep(PIVOT_LOCAL, np.linspace(FLAP_CLOSED, FLAP_OPEN, 9)); p.write_text(json.dumps(dict(key=key, rows=r.tolist()))); return r


H = hinge_table()
_t = np.unique(H[:, 0])
M_MAX = np.interp(TH, _t, [H[H[:, 0] == t, 5].max() for t in _t]) * HALF_SPAN / 1000   # N.m per neck
M_MIN = np.interp(TH, _t, [H[H[:, 0] == t, 5].min() for t in _t]) * HALF_SPAN / 1000
SPR = np.interp(TH, [FLAP_OPEN, FLAP_CLOSED], [SPRING_NM[1], SPRING_NM[0]])


def circ(c0, r0, c1, r1, side):
    d = c1 - c0; L = np.hypot(*d.T)
    a = (r0**2 - r1**2 + L**2) / (2 * L); h2 = r0**2 - a**2
    if np.any(h2 < 0): return None
    h = np.sqrt(h2); u = d / L[:, None]
    return c0 + a[:, None] * u + side * h[:, None] * np.c_[-u[:, 1], u[:, 0]]


def solve_linkage(x, cyl):
    """x = crank pivot s, z; aft arm r2; link length; over-centre angle; drive pin local x, y; cylinder tilt; arm-to-arm angle."""
    os_, oz, r2, Lk, dx, dy, psi, gam = x
    O = np.array([os_, oz]); D = flap_points([dx, dy], 0, PIVOT_LOCAL)
    Ds = np.array([flap_points([dx, dy], t, PIVOT_LOCAL)[0] for t in TH])
    C = circ(np.broadcast_to(O, Ds.shape), r2, Ds, Lk, +1)
    if C is None: return None
    pc = np.unwrap(np.arctan2(*(C - O).T[::-1])); dphi = pc - pc[0]
    L0 = pin_to_pin(cyl) + SPACE; need = cyl["stroke"] - SPACE
    e = np.array([np.cos(np.radians(psi)), np.sin(np.radians(psi))])

    def travel(r1):
        B = O + r1 * np.c_[np.cos(pc + np.radians(gam)), np.sin(pc + np.radians(gam))]
        A = B[0] - L0 * e
        return B, A, np.hypot(*(B - A).T) - L0
    lo, hi = 8.0, 90.0
    if travel(hi)[2][-1] < need or travel(lo)[2][-1] > need: return None
    for _ in range(40):
        r1 = (lo + hi) / 2
        if travel(r1)[2][-1] < need: lo = r1
        else: hi = r1
    B, A, l = travel(r1)
    if np.any(np.diff(l) <= 0): return None
    dldth = -np.gradient(l, np.radians(TH), edge_order=2)      # mm of rod per rad of flap opening
    F = (M_MAX * FRICTION + SPR) * 1000 / np.maximum(dldth, 1e-3)
    dldphi = np.gradient(l, pc, edge_order=2) if np.ptp(pc) > 1e-6 else dldth
    return dict(O=O, A=A, B=B, C=C, D=Ds, r1=r1, r2=r2, Lk=Lk, l=l, F=F, dldth=dldth, phi=np.degrees(dphi), oc=over_centre(O, C, Ds), T_crank=F * dldphi / 1000)


def over_centre(O, C, D):
    a = C - O; b = D - C
    return np.degrees(np.arctan2(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0], (a * b).sum(1)))   # 0 = in line


def pt_poly(p, poly):
    """Signed distance from points to a closed outline (negative inside)."""
    p = np.atleast_2d(p); a = poly; b = np.roll(poly, -1, axis=0); ab = b - a
    t = np.clip(((p[:, None] - a) * ab).sum(-1) / np.maximum((ab**2).sum(-1), 1e-12), 0, 1)
    d = np.hypot(*np.moveaxis(p[:, None] - (a + t[..., None] * ab), -1, 0)).min(1)
    q0, q1 = a[None], b[None]; y = p[:, 1:2]
    c = (q0[..., 1] > y) != (q1[..., 1] > y)
    with np.errstate(divide="ignore", invalid="ignore"):
        x = (q1[..., 0] - q0[..., 0]) * (y - q0[..., 1]) / (q1[..., 1] - q0[..., 1]) + q0[..., 0]
    ins = (c & (p[:, 0:1] < x)).sum(1) % 2 == 1
    return np.where(ins, -d, d)


def seg(p, a, b):
    ab = b - a; t = np.clip(((p - a) * ab).sum(-1) / (ab**2).sum(-1), 0, 1); return np.hypot(*(p - a - t[:, None] * ab).T)


def gaps(r, cyl):
    """Clearances in the side view (mm, bare metal to metal); every one must be positive."""
    g = {}; R = cyl["od"] / 2
    k = range(0, len(TH), 5); fl = {i: flap_points(FL, TH[i], PIVOT_LOCAL) for i in k}
    body = r["A"] + np.linspace(0, 1, 9)[:, None] * (pin_to_pin(cyl) - cyl["fork"] - 6) * ((r["B"][0] - r["A"]) / np.hypot(*(r["B"][0] - r["A"])))
    g["cylinder to main wing"] = pt_poly(body, MAIN_PTS).min() - R - 3
    g["fork to main wing"] = pt_poly(r["B"], MAIN_PTS).min() - 9 - 3
    g["fork to link"] = min(seg(r["B"], r["C"], r["D"]).min() - 9 - 9 - 1, 99)
    g["crank pivot to flap"] = min(pt_poly(r["O"], fl[i]).min() for i in k) - 13 - 2
    g["crank pin to flap"] = min(pt_poly(r["C"][i], fl[i]).min() for i in k) - 9 - 1
    g["crank pin to main wing"] = pt_poly(r["C"], MAIN_PTS).min() - 9 - 1
    g["fork to flap"] = min(pt_poly(r["B"][i], fl[i]).min() for i in k) - 9 - 2
    g["cylinder to crank pivot"] = seg(r["O"][None], r["A"], r["A"] + (body[-1] - r["A"]))[0] - R - 13 - 2
    P = flap_points(PIVOT_LOCAL, 0, PIVOT_LOCAL)[0]
    g["crank pivot to flap pivot"] = np.hypot(*(r["O"] - P)) - 30
    g["crank pin to flap pivot"] = np.hypot(*(r["C"] - P).T).min() - 26
    g["link to crank pivot"] = np.hypot(*(r["D"] - r["O"]).T).min() - 9 - 9
    return g


LIM = [(4170, 4262), (1225, 1300), (16, 45), (18, 60), (4, 30), (12, 24), (-6, 16), (-190, -60)]


def cost(x, cyl):
    r = solve_linkage(x, cyl)
    if r is None: return 1e4
    pen = sum(max(0, -v) for v in gaps(r, cyl).values()) * 60
    pen += max(0, 3 - r["oc"][0] * np.sign(r["oc"][-1])) * 200 + max(0, abs(r["oc"][0]) - 14) * 60      # just short of dead centre when closed
    pen += max(0, abs(r["oc"]).max() - 125) * 20                                                   # stay clear of folding flat
    pen += max(0, 3985 - r["A"][0]) * 20 + max(0, r["O"][1] - 1285) * 20
    ang = np.degrees(np.arccos(np.clip(((r["B"] - r["O"]) * (r["B"] - r["A"])).sum(1) / (r["r1"] * np.hypot(*(r["B"] - r["A"]).T)), -1, 1)))
    pen += max(0, 35 - np.minimum(ang, 180 - ang).min()) * 30                                       # rod keeps a useful angle on the crank
    return r["F"].max() + pen + 0.6 * max(0, r["O"][1] - 1262)


def run(name, seed=3, maxiter=140):
    c = CYL[name]; o = differential_evolution(cost, LIM, args=(c,), seed=seed, maxiter=maxiter, popsize=10, tol=1e-6, polish=False, init="sobol")
    return o.x, o.fun, solve_linkage(o.x, c)


def main():
    from concurrent.futures import ProcessPoolExecutor
    jobs = [(n, s) for n in CYL for s in (1, 2, 3)]
    best = {}
    with ProcessPoolExecutor(12) as ex:
        for (n, s), (x, f, r) in zip(jobs, ex.map(run, *zip(*jobs))):
            if r is not None and (n not in best or f < best[n][1]): best[n] = (x, f, r)
    out = {}
    for n, (x, f, r) in best.items():
        c = CYL[n]; push = np.pi / 4 * c["bore"]**2 * PUMP_MPA; g = gaps(r, c)
        print(f"{n}: peak rod force {r['F'].max():5.0f} N, cylinder has {push:4.0f} N at {PUMP_MPA} MPa -> margin {push / r['F'].max():.2f}x | "
              f"oil {2 * np.pi / 4 * c['bore']**2 * c['stroke'] / 1000:.0f} mL both sides | r1 {r['r1']:.1f} r2 {r['r2']:.1f} link {r['Lk']:.1f} | tightest gap {min(g.values()):.1f} ({min(g, key=g.get)}) | A s={r['A'][0]:.0f} | over-centre {r['oc'][0]:.1f} deg")
        out[n] = x.tolist()
    (CACHE / "linkage_x.json").write_text(json.dumps(out))


if __name__ == "__main__":
    print("closing torque per neck at 230 km/h, closed->open:", (M_MIN[[0, 8, 16, 26]]).round(1), "to", M_MAX[[0, 8, 16, 26]].round(1), "N.m; springs add", SPRING_NM)
    main()
