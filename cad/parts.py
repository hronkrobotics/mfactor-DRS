"""Every part of the DRS wing as real solids, in the kit frame (X forward, Y left, Z up, mm).

Side-view points are (s, z) with s = -X. `Part` carries how each piece is made, so the exporter knows whether it becomes
an STL (printed), a DXF (cut from plate) or just a reference body (bought).
"""
import json, os
os.environ.setdefault("OMP_NUM_THREADS", "2")
from dataclasses import dataclass, field
from pathlib import Path
import numpy as np
from build123d import (Axis, Box, Compound, Cylinder, Edge, Face, Location, Plane, Polyline, Pos, Rot, Solid, Spline, Torus, Vector, Wire,
                       extrude, fillet, make_face)
from params import *
from airfoil import section, camber_line
from mechanism import C_, G, P, pose, theta_at

H = Path(__file__).parent
# ---- plate stack across one swan neck, measured from its centre plane (y = 300) ---------------------------------
PLATE, GAP = 6.0, 36.0                       # two 6 mm neck plates, 36 mm apart (30 mm cylinder + 3 mm each side)
NECK_OUT = GAP / 2 + PLATE                   # 24: outer face of the neck
CRANK_T, LINK_T, RIB_T = 8.0, 4.0, 8.0
SPAR_F, SPAR_R, SPAR_FLAP = 25.4, 15.875, 12.7      # 1 in, 5/8 in, 1/2 in tube
SPAR_F_X, SPAR_R_X, SPAR_FLAP_X = 68.6, 150.0, 37.0 # along the chord
FIT = 0.15                                   # radial clearance for tubes in plates and prints
SKIN = 2.4                                   # three 0.8 mm lines
TIP_LE, TIP_TE = 18.0, 15.0                  # planform: main nose sweeps back 18 and flap tail forward 15 at the tips
TIP_GAP = 3.0


@dataclass
class Part:
    name: str
    shape: object
    kind: str                                # print / plate / buy
    material: str
    color: tuple
    moves: str = ""                          # "", flap, crank, link, rod, body
    qty: int = 1
    note: str = ""
    up: tuple = (0, 0, 1)                    # which car direction points up on the print bed
    density: float = 0.0


# ---- 2D helpers -------------------------------------------------------------------------------------------------
def v3(p, y):
    return Vector(-p[0], y, p[1])


def prism(wire_edges, y0, y1):
    """Extrude a closed set of edges drawn at y0 to y1."""
    f = Face(Wire(wire_edges)); return Solid.extrude(f, Vector(0, y1 - y0, 0))


def poly(pts, y0, y1):
    return prism(Wire.make_polygon([v3(p, y0) for p in pts], close=True).edges(), y0, y1)


def rod(p, r, y0, y1):
    """Round bar along Y through side-view point p."""
    return Solid.make_cylinder(r, y1 - y0, Plane(origin=v3(p, y0), z_dir=(0, 1, 0)))


def hull_plate(discs, y0, y1):
    """Rounded plate wrapped tight around discs [(point, radius)]."""
    from shapely.geometry import Point
    from shapely.ops import unary_union
    u = unary_union([Point(*p).buffer(r, 48) for p, r in discs]).convex_hull
    return poly(np.array(u.exterior.coords)[:-1], y0, y1)


def foil_edges(pts, y):
    """Closed airfoil outline. Cut at the nose: the CAD kernel misjudges areas bounded by one tail-to-tail spline by ~15%."""
    n = [v3(p, y) for p in pts]; e = Edge.make_spline(n); return [e.trim(0, .5), e.trim(.5, 1), Edge.make_line(n[-1], n[0])]


def inner_section(sec, wall, x_end):
    """The hollow inside a section: same number of points for every section so lofts stay matched."""
    m = len(sec) // 2; top, bot = sec[:m + 1][::-1], sec[m:]          # both nose -> tail
    def off(q, sign):
        t = np.gradient(q, axis=0); t /= np.hypot(*t.T)[:, None]; return q + sign * wall * np.c_[-t[:, 1], t[:, 0]]
    c = sec[:, 0].max(); xs = 0.5 * (1 - np.cos(np.linspace(0, np.pi, 24)))
    x = wall * 1.15 + xs * (x_end * c - wall * 1.15)
    a, b = off(top, -1), off(bot, +1)
    ya = np.interp(x, *a[np.argsort(a[:, 0])].T); yb = np.interp(x, *b[np.argsort(b[:, 0])].T)
    mid = (ya + yb) / 2; half = np.maximum((ya - yb) / 2, 0.35); half[0] = 0.0
    return np.vstack([np.c_[x, mid + half][::-1], np.c_[x, mid - half][1:]])


# ---- wing sections ----------------------------------------------------------------------------------------------
def taper(y):
    """0 inboard of the necks, easing to 1 at the tips, like the ducktail's corners."""
    t = np.clip((abs(y) - NECK_Y) / (HALF_SPAN - NECK_Y), 0, 1); return t * t * (3 - 2 * t) * 0.5 + 0.5 * t * t


def _dist(q, p):
    a, b = q[:-1], q[1:]; ab = b - a; t = np.clip(((p - a) * ab).sum(1) / (ab**2).sum(1), 0, 1); return np.hypot(*(p - a - t[:, None] * ab).T).min()


def walls(sec, p, r):
    """Printed wall left above and below a tube of radius r at p (full outline, tail -> top -> nose -> bottom -> tail)."""
    m = len(sec) // 2; return _dist(sec[:m + 1], p) - r, _dist(sec[m:], p) - r


def _turn(s, about, a):
    return (s - about) @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]]) + about


def _centre(s, about, p):
    """Turn a section slightly about a fixed point until the tube at p has equal wall on both sides."""
    from scipy.optimize import brentq
    f = lambda a: np.subtract(*walls(_turn(s, about, a), p, 0)); return brentq(f, -0.12, 0.12)


def _mid(f, x):
    from scipy.optimize import brentq
    s = section(**f, n=60); y0 = float(camber_line(f["chord"], f["camber"], f["pos"], x))
    return np.array([x, brentq(lambda y: np.subtract(*walls(s, np.array([x, y]), 0)), y0 - 4, y0 + 4)])


SPAR_F_L, SPAR_R_L, SPAR_FLAP_L = _mid(MAIN, SPAR_F_X), _mid(MAIN, SPAR_R_X), _mid(FLAP, SPAR_FLAP_X)
SPAR_F_P, SPAR_R_P = place(SPAR_F_L[None], MAIN_LE, MAIN_AOA)[0], place(SPAR_R_L[None], MAIN_LE, MAIN_AOA)[0]
def fl(p): return flap_points(p, FLAP_CLOSED, PIVOT_LOCAL)[0]


def main_sec(y, inner=False):
    """Main plane section at y; the trailing edge (slot side) stays straight and the front spar stays centred."""
    d = TIP_LE * taper(y); k = {**MAIN, "chord": MAIN["chord"] - d}; s = section(**k, n=36) + [d, 0.0]; tail = np.array([MAIN["chord"], 0.0])
    a = _centre(s, tail, SPAR_F_L) if d > 0 else 0.0
    if inner: s = inner_section(section(**k, n=36), SKIN, 0.90) + [d, 0.0]
    return place(_turn(s, tail, a), MAIN_LE, MAIN_AOA)


def flap_sec(y, theta=FLAP_CLOSED, inner=False):
    """Flap section at y; the nose (slot side) stays straight and the tail line curves in towards the tips."""
    c = FLAP["chord"] - TIP_TE * taper(y); s = section(**{**FLAP, "chord": c}, n=32)
    a = _centre(s, np.zeros(2), SPAR_FLAP_L) if c < FLAP["chord"] else 0.0
    if inner: s = inner_section(s, SKIN, 0.84)
    return flap_points(_turn(s, np.zeros(2), a), theta, PIVOT_LOCAL)


def wing_piece(sec, y0, y1, sockets, webs, frame):
    """Hollow printed wing segment between y0 and y1: 2.4 mm skin, a full tube socket at each spar and thin webs."""
    ys = [y0, y1] if max(abs(y0), abs(y1)) <= NECK_Y + 30 else list(np.linspace(y0, y1, 6))
    def skin(inner):
        ws = [Wire(foil_edges(sec(y, inner=inner), y)) for y in ys]
        return Solid.extrude(Face(ws[0]), Vector(0, y1 - y0, 0)) if len(ys) == 2 else Solid.make_loft(ws)
    outer, core = skin(False), skin(True); L, a = y1 - y0, y0
    for p, r in sockets: core = core - rod(p, r + FIT + SKIN, a - 1, a + L + 1)
    for q in webs:                                                    # webs square to the chord
        p0, p1 = frame([q - 0.8, -60]), frame([q + 0.8, -60]); p2, p3 = frame([q + 0.8, 60]), frame([q - 0.8, 60])
        core = core - poly([p0, p1, p2, p3], a - 1, a + L + 1)
    body = outer - core
    for p, r in sockets: body = body - rod(p, r + FIT, a - 1, a + L + 1)
    return max(body.solids(), key=lambda q: q.volume)


# ---- trunk lid and feet -----------------------------------------------------------------------------------------
_L = json.load(open(H / "lid.json")); LS, LY, LZ = np.array(_L["s"]), np.array(_L["y"]), np.array(_L["z"])
FOOT_S = (3866.0, 4044.0); PAD_S = (3852.0, 4051.0)
_m = (LS >= PAD_S[0] - 2) & (LS <= PAD_S[1] + 1); _n = np.abs(LY - NECK_Y) <= 70
_b, _a = np.polyfit(LS[_m], LZ[_m][:, _n].mean(1), 1)
_up = (LZ[_m][:, _n] - (_a + _b * LS[_m])[:, None]).max() + 4.0         # the pad is never thinner than 4 mm
FOOT_SLOPE = _b
def foot_z(s): return _a + _b * s + _up
FOOT_BOLTS = [3888.0, 3955.0, 4022.0]


def lid_z(s, y):
    """Smooth lid height: a cubic-by-quadratic fit to the sampled skin (it irons out the model's flat facets)."""
    return (np.vander(np.atleast_1d((np.asarray(s) - 3960) / 100), 4) @ _K @ np.vander(np.atleast_1d((np.asarray(y) - 300) / 80), 3).T).squeeze()


_K = np.linalg.pinv(np.vander((LS - 3960) / 100, 4)) @ LZ @ np.linalg.pinv(np.vander((LY - 300) / 80, 3)).T


def lid_solid(y0):
    """Everything under the lid skin around one foot, lofted through cross-sections, for cutting the pad."""
    ws = []
    for s in np.linspace(3846, 4060, 7):
        q = [Vector(-s, y, float(lid_z(s, y))) for y in np.linspace(222, 378, 7)]; a, b = Vector(-s, 378, 880), Vector(-s, 222, 880)
        ws.append(Wire([Edge.make_spline(q), Edge.make_line(q[-1], a), Edge.make_line(a, b), Edge.make_line(b, q[0])]))
    return Solid.make_loft(ws)


# ---- swan neck --------------------------------------------------------------------------------------------------
FRONT = [(3862, foot_z(3862) + 8), (3866, 1012), (3876, 1072), (3893, 1130), (3922, 1185), (3965, 1229), (4030, 1259), (4105, 1275), (4180, 1284), (4245, 1287), (4296, 1282)]
_d = pose(FLAP_CLOSED)["B"] - np.array(G["O"]); _d = _d / np.hypot(*_d)
_k = 4.0 / G["r1"]                                                         # taper of the arm edge, 13 -> 9 mm
STOP = np.array(G["O"]) + 14 * _d + ((7.0 + 13.0 - 14 * _k) / np.sqrt(1 - _k**2) + 0.05) * np.array([_d[1], -_d[0]])      # 7 mm bush touching it
SPACERS = [np.array(q, float) for q in ((3916, 1090), (3948, 1186), (4085, 1246))]
SPRING_PIN = P + 21 * np.array([np.cos(np.radians(152)), np.sin(np.radians(152))])


_A, _e = np.array(G["A"]), pose((FLAP_CLOSED + FLAP_OPEN) / 2)["B"] - np.array(G["A"]); _e = _e / np.hypot(*_e)
WINDOW = [_A + 36 * _e, _A + 104 * _e]                                    # slot over the cylinder: ports, bleeding, and it shows the hydraulics


def try_fillet(shape, points, r, tol=1.5):
    """Round the plate corners nearest the given side-view points."""
    for q in points:
        es = [e for e in shape.edges() if abs((e @ 0).Y - (e @ 1).Y) > PLATE - .5 and np.hypot(-(e @ .5).X - q[0], (e @ .5).Z - q[1]) < tol]
        for rr in (r, r * .6, r * .3):
            try:
                n = shape.fillet(rr, es)
                if n.is_valid: shape = n; break
            except Exception: pass
    return shape


def neck_plate(y0):
    y1 = y0 + PLATE; sec = main_sec(0)
    top = Edge.make_spline([v3(p, y0) for p in FRONT])
    low = [FRONT[-1], (4306, 1272), (4300, 1254.5), (4262, 1250), (4200, 1233), (4188, 1229), (4168, 1200), (4160, 1163), (4100, 1150), (4040, 1150), (4002, 1152)]
    back = [(3975, 1150), (3960, 1120), (3958, 1080), (3966, 1040), (3990, 1005), (4042, foot_z(4042) + 24), (4042, foot_z(4042) + 8), FRONT[0]]
    pts = [v3(p, y0) for p in low]; e = [top] + [Edge.make_line(a, b) for a, b in zip(pts[:-1], pts[1:])]
    e += [Edge.make_line(pts[-1], v3(back[0], y0)), Edge.make_spline([v3(p, y0) for p in back[:6]])]
    e += [Edge.make_line(v3(a, y0), v3(b, y0)) for a, b in zip(back[5:-1], back[6:])]
    leg = prism(e, y0, y1)
    rib = prism(foil_edges(sec, y0), y0, y1)
    body = leg + rib + rod(P, 13, y0, y1) + rod(G["O"], 15, y0, y1)
    body = try_fillet(body.solids()[0] if len(body.solids()) == 1 else max(body.solids(), key=lambda q: q.volume), [(4168, 1200), (4262, 1250)], 20)
    body = try_fillet(body, [back[5]], 14); body = try_fillet(body, [back[6]], 8)
    body = body - hull_plate([(WINDOW[0], 14), (WINDOW[1], 14)], y0 - 1, y1 + 1)
    holes = [(SPAR_F_P, SPAR_F / 2 + FIT), (SPAR_R_P, SPAR_R / 2 + FIT), (G["A"], 5.05), (G["O"], 5.05), (P, 5.05), (STOP, 4.2), (SPRING_PIN, 1.75)]
    holes += [(q, 3.3) for q in SPACERS] + [((s, foot_z(s) + 26), 4.3) for s in FOOT_BOLTS]
    for p, r in holes: body = body - rod(p, r, y0 - 1, y1 + 1)
    return max(body.solids(), key=lambda q: q.volume)


def fairing(y0):
    """Rounded nose strip that closes the front and top of the neck from the lid to the tail; two halves split on the centre plane."""
    path = Edge.make_spline([v3(p, y0) for p in FRONT]); w, t, n = NECK_OUT, 13.0, 5.0
    pl = Plane(origin=path @ 0, x_dir=(0, 1, 0), z_dir=path % 0)
    out = pl.y_dir if (pl.y_dir.X > 0) else -pl.y_dir                   # towards the front of the car
    g = GAP / 2 - .3
    def prof(o):
        q = lambda a, b: o + Vector(0, 1, 0) * a + out * b
        arc = Edge.make_spline([q(w * np.cos(a), .3 + t * np.sin(a)) for a in np.linspace(0, np.pi / 2, 9)])
        return Wire([arc, Edge.make_line(q(0, .3 + t), q(0, -n)), Edge.make_line(q(0, -n), q(g, -n)), Edge.make_line(q(g, -n), q(g, .3)), Edge.make_line(q(g, .3), q(w, .3))])
    k = Solid.sweep(prof(path @ 0), path=path) + Solid.extrude(Face(prof(path @ 0)), (path % 0) * -22)
    a, b = 3800, 3900
    k = k - poly([(a, foot_z(a) - 80), (b, foot_z(b) - 80), (b, foot_z(b)), (a, foot_z(a))], y0 - 40, y0 + 40)      # sits on the pad
    k = k - poly([(4286, 1330), (4400, 1330), (4400, 1200), (4270, 1200), (4270, 1281)], y0 - 40, y0 + 40)           # raked tail, clear of the flap ear
    return max(k.solids(), key=lambda q: q.volume)


# ---- moving linkage (drawn at the pose given) -------------------------------------------------------------------
def crank(p, y0):
    y = (y0 - CRANK_T / 2, y0 + CRANK_T / 2); O, B, C = p["O"], p["B"], p["C"]
    k = hull_plate([(O, 13), (B, 9)], *y) + hull_plate([(O, 13), (C, 9)], *y)
    for q, r in ((O, 6.0), (B, 4.05), (C, 5.0)): k = k - rod(q, r, y[0] - 1, y[1] + 1)
    return k.solids()[0]


def link(p, y0, side):
    a = CRANK_T / 2 + 0.6; y = (y0 + a, y0 + a + LINK_T) if side > 0 else (y0 - a - LINK_T, y0 - a)
    k = hull_plate([(p["C"], 9), (p["D"], 9)], *y)
    for q in (p["C"], p["D"]): k = k - rod(q, 4.05, y[0] - 1, y[1] + 1)
    return k.solids()[0]


def cylinder_parts(p, y0):
    """SMC CHMC20-25 from its catalogue dimensions, plus an 8x16 fork head (DIN 71752)."""
    A, B = v3(p["A"], y0), v3(p["B"], y0); e = (B - A).normalized(); L = (B - A).length
    c = lambda a, b, r: Solid.make_cylinder(r, b - a, Plane(origin=A + e * a, z_dir=e))
    S = 81 + C_["stroke"]; ax = lambda a, w, h, l: Box(l, w, h).locate(Location(Plane(origin=A + e * a, x_dir=e, z_dir=e.cross(Vector(0, 1, 0)))))
    body = c(14, 14 + S, C_["od"] / 2) + c(14 + S, 14 + S + 16, 11.0) + (ax(7, 16, 20, 14) + rod(p["A"], 10, y0 - 8, y0 + 8)) - rod(p["A"], 5.05, y0 - 9, y0 + 9)
    body = body - c(14 + S - 30, 14 + S + 20, 5.1)                      # bore for the rod
    ram = c(14 + S - 25, L - C_["fork"] + FORK_IN, 5.0)
    f = c(L - 32, L - 12, 7.0) + hull_plate([(p["B"], 8), (p["B"] - 14 * np.array([-e.X, e.Z]), 8)], y0 - 8, y0 + 8)
    f = f - hull_plate([(p["B"], 9), (p["B"] - 9 * np.array([-e.X, e.Z]), 9)], y0 - 4.15, y0 + 4.15) - rod(p["B"], 4.0, y0 - 9, y0 + 9)
    return body, ram, f


def flap_rib(y0):
    """8 mm plate between two flap segments; its ear carries the pivot and the drive pin, so plastic never does."""
    y = (y0 - RIB_T / 2, y0 + RIB_T / 2); D = fl(G["D_local"]); sec = flap_sec(0)
    k = prism(foil_edges(sec, y[0]), *y) + hull_plate([(P, 13), (fl([88, 2]), 9)], *y) + hull_plate([(D, 10), (fl([30, 2]), 9)], *y) + hull_plate([(fl([88, 4]), 5), (fl([30, 4]), 5)], *y)
    for q, r in ((P, 6.0), (D, 5.0), (fl(SPAR_FLAP_L), SPAR_FLAP / 2 + FIT)): k = k - rod(q, r, y[0] - 1, y[1] + 1)
    return max(k.solids(), key=lambda q: q.volume)


def flap_end_rib(y1):
    y = (y1 - 4, y1); k = prism(foil_edges(flap_sec(y1), y[0]), *y) + hull_plate([(P, 11), (fl([86, 1]), 8)], *y)
    for q, r in ((P, 6.0), (fl(SPAR_FLAP_L), SPAR_FLAP / 2 + FIT)): k = k - rod(q, r, y[0] - 1, y[1] + 1)
    return max(k.solids(), key=lambda q: q.volume)


def endplate(y0):
    """Outline picks up the car: lower edge parallel to the trunk deck, upper edge falls with the roofline, kicked-up tail."""
    pts = [(3972, 1128), (3990, 1212), (4120, 1262), (4338, 1304), (4362, 1296), (4350, 1180), (4300, 1084), (4030, 1100)]
    e = Wire.make_polygon([v3(p, y0) for p in pts], close=True).edges(); k = prism(e, y0, y0 + 6)
    vert = [q for q in k.edges() if abs((q @ 0).Y - (q @ 1).Y) > 5]
    k = k.fillet(9, vert); face_out = [q for q in k.edges() if min((q @ 0).Y, (q @ 1).Y) > y0 + 5.9]
    try:
        n = k.fillet(2.2, face_out); k = n if n.is_valid else k
    except Exception: pass
    for q, r in ((SPAR_F_P, 4.2), (SPAR_R_P, 4.2), (P, 5.05)): k = k - rod(q, r, y0 - 1, y0 + 7)
    return max(k.solids(), key=lambda q: q.volume)


def angle(y0, side):
    """40 x 40 x 5 aluminium angle bolting the neck to the lid."""
    a, b = FOOT_S; zf = foot_z; y = lambda d: y0 + side * d
    up = [(a, zf(a)), (b, zf(b)), (b, zf(b) + 40), (a, zf(a) + 40)]; fl_ = [(a, zf(a)), (b, zf(b)), (b, zf(b) + 5), (a, zf(a) + 5)]
    lo, hi = sorted((y(NECK_OUT), y(NECK_OUT + 5))); l2, h2 = sorted((y(NECK_OUT), y(NECK_OUT + 40)))
    k = poly(up, lo, hi) + poly(fl_, l2, h2)
    for s in FOOT_BOLTS:
        k = k - rod((s, zf(s) + 26), 4.3, lo - 1, hi + 1)
        k = k - Solid.make_cylinder(4.3, 60, Plane(origin=Vector(-s, y(NECK_OUT + 24), zf(s) - 30)))
    return k.solids()[0]


def pad(y0):
    """Printed pad cut to the real lid surface: flat on top for the angles, body-hugging underneath."""
    a, b = PAD_S; w = NECK_OUT + 45
    k = poly([(a, foot_z(a) - 30), (b, foot_z(b) - 30), (b, foot_z(b)), (a, foot_z(a))], y0 - w, y0 + w)
    k = k.fillet(14, [q for q in k.edges() if abs((q @ 0).Z - (q @ 1).Z) > 25 and abs((q @ 0).Y - (q @ 1).Y) < .1 and abs((q @ 0).X - (q @ 1).X) < .1]) - lid_solid(y0)
    for s in FOOT_BOLTS:
        for sd in (-1, 1): k = k - Solid.make_cylinder(4.3, 80, Plane(origin=Vector(-s, y0 + sd * (NECK_OUT + 24), foot_z(s) - 60)))
    k = k - Solid.make_cylinder(10, 80, Plane(origin=Vector(-3990, y0, foot_z(3990) - 60)))      # two hydraulic lines
    return max(k.solids(), key=lambda q: q.volume)


def spring(y0, y1):
    r, d = 12.0, 3.0; n = 4; k = None
    for i in range(n):
        t = Solid.make_torus(r, d / 2, Plane(origin=v3(P, y0 + (i + .5) * (y1 - y0) / n), z_dir=(0, 1, 0))); k = t if k is None else k + t
    return k


def tube(p, od, idd, y0, y1): return rod(p, od / 2, y0, y1) - rod(p, idd / 2, y0 - 1, y1 + 1)
