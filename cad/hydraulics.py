"""The cylinder, rod fork, elbows and hoses inside one neck.

Cylinder: every size with a letter is from SMC's dimension drawing for CHMC, bore 20 (HC-A catalogue, printed page 51). Threads are drawn
as plain rods. The tube diameter is not dimensioned there, so it is scaled off the drawing.
Fork: DIN 71752 8x16 M8. Elbows and hose: -4 size, from supplier data; buy to fit these envelopes.
"""
import numpy as np
from build123d import Axis, Edge, Face, Location, Plane, Solid, Vector, Wire, Box
from params import CYL, FORK_IN

# SMC CHMC20 -------------------------------------------------------------------------------------------------------
A_, B1, CD, CX, D, F, GA, GB, H_, H1, I_, IA, K, N, NA, NB, NC, NN, RR, S, U = 18, 13, 10, 16, 10, 16, 12, 8, 41, 5, 30, 23, 5, 13, 26, 19, 15, 22, 13.5, 81, 14
TUBE = 28.0                                  # scaled off the drawing
STROKE = 25
FACE = U + S + STROKE                        # clevis pin to the front cover's face
T_REAR, T_FRONT = U + GB, FACE - GA          # ports, measured from the clevis pin
# DIN 71752 8x16 ------------------------------------------------------------------------------------------------------
FA, FB, FD1, FD3, FG, FL2, FL3 = 16, 8, 8, 14, 16, 32, 42
# -4 plumbing -----------------------------------------------------------------------------------------------------------
HOSE_OD, HOSE_R = 8.64, 38.1                 # Danfoss S-4 braided PTFE: outside diameter, smallest bend radius
DROP, IN = 24.0, 6.0                         # elbow: port thread end to outlet centre line; thread hidden in the port
RISE = I_ / 2 + DROP - IN                    # outlet centre line above the cylinder axis: 33 mm
END = 52.0                                   # elbow centre to where the hose becomes free
CLOCK = (-10.0, 10.0)                        # elbows turned sideways (deg) so the front hose passes the rear elbow: rear, front
SLOT_S, SLOT = 3926.0, (28.0, 18.0)          # hose slot in the foot pad and lid: across the car x along it


def frame(p, y0):
    """Point maker in the cylinder's own frame: t along the rod from the clevis pin, r towards the ports, y across."""
    A, B = np.array(p["A"]), np.array(p["B"]); e = (B - A) / np.hypot(*(B - A)); n = np.array([-e[1], e[0]])
    vec = lambda t, r, y: np.array([-(t * e[0] + r * n[0]), y, t * e[1] + r * n[1]])
    return (lambda t, r=0.0, y=0.0: vec(t, r, y) + np.array([-A[0], y0, A[1]])), vec, float(np.hypot(*(B - A)))


V = lambda q: Vector(*[float(c) for c in q])


def bar(a, b, r):
    return Solid.make_cylinder(r, float(np.linalg.norm(b - a)), Plane(origin=V(a), z_dir=V(b - a)))


def block(at, vec, t0, t1, hy, r0, r1):
    """Rectangular block in the cylinder frame: t0..t1 along, +-hy across, r0..r1 up."""
    x, z = vec(1, 0, 0), vec(0, 1, 0); c = at((t0 + t1) / 2, (r0 + r1) / 2)
    return Solid.make_box(t1 - t0, 2 * hy, r1 - r0, Plane(origin=V(c - x * (t1 - t0) / 2 - z * (r1 - r0) / 2 - np.cross(z, x) * hy), x_dir=V(x), z_dir=V(z)))


def hexbar(a, b, af, up):
    d = (b - a) / np.linalg.norm(b - a); u = up - d * (up @ d); u /= np.linalg.norm(u); w = np.cross(d, u); R = af / np.sqrt(3)
    f = Face(Wire.make_polygon([V(a + R * (np.cos(q) * u + np.sin(q) * w)) for q in np.arange(6) * np.pi / 3], close=True))
    return Solid.extrude(f, V(b - a))


def cylinder(p, y0):
    """(body, rod with lock nut, fork) at a linkage pose."""
    at, vec, L = frame(p, y0); y = np.array([0, 1, 0.0]); ax = lambda t0, t1, r: bar(at(t0), at(t1), r)
    lug = (bar(at(0) - y * CX / 2, at(0) + y * CX / 2, RR) + block(at, vec, 0, U + 1, CX / 2, -RR, RR)) & ax(-RR - 1, U + 1, I_ / 2)
    front = ax(FACE - NB, FACE - N, I_ / 2) + (ax(FACE - N, FACE, I_ / 2) & block(at, vec, FACE - N, FACE, NA / 2, -16, 16))
    body = lug + ax(U, U + NC, I_ / 2) + ax(U + NC, FACE - NB, TUBE / 2) + front + ax(FACE, FACE + 3, IA / 2) + ax(FACE + 3, FACE + F, NN / 2)
    body = body - bar(at(0) - y * 9, at(0) + y * 9, CD / 2 + .05) - ax(FACE - NB, FACE + F + 1, D / 2 + .05)
    for t in (T_REAR, T_FRONT): body = body - bar(at(t, I_ / 2 - 8), at(t, I_ / 2 + 1), 4.9)
    tip = L - FL2 + FORK_IN                                       # rod end inside the fork
    rod = ax(FACE - NB + 2, tip - A_, D / 2) + ax(tip - A_, tip, 4.0) + (hexbar(at(L - FL2 - H1), at(L - FL2), B1, vec(0, 1, 0)))
    neck = ax(L - FL2, L - FL2 + 12, FD3 / 2); jaw = block(at, vec, L - FL2 + 12, L + FL3 - FL2, FA / 2, -FA / 2, FA / 2)
    fork = neck + jaw - block(at, vec, L - FG, L + 20, FB / 2 + .1, -10, 10) - bar(at(L) - y * 9, at(L) + y * 9, FD1 / 2) - ax(L - FL2 - 1, tip, 4.0)
    return tuple(max(q.solids(), key=lambda k: k.volume) for q in (body, rod, fork))


def elbow(p, y0, i):
    """Elbow, swivel nut and hose end on port i (0 rear, 1 front)."""
    at, vec, _ = frame(p, y0); t = (T_REAR, T_FRONT)[i]; c = at(t, RISE); a = np.radians(CLOCK[i]); d = vec(-np.cos(a), 0, np.sin(a)); n = vec(0, 1, 0)
    k = bar(at(t, I_ / 2 - IN), c, 4.8) + hexbar(at(t, I_ / 2 + 1), at(t, I_ / 2 + 8), 11.0, vec(1, 0, 0)) + Solid.make_sphere(6.8, Plane(origin=V(c)), -90, 90, 360)
    return k + bar(c, c + d * 20, 5.5) + hexbar(c + d * 16, c + d * 31, 14.3, n) + bar(c + d * 31, c + d * END, 6.3)


def hose_path(p, y0, i, foot_z, m=40):
    """Hose centre line as points, from the hose end down the leg and out through the lid."""
    at, vec, _ = frame(p, y0); a = np.radians(CLOCK[i]); d = vec(-np.cos(a), 0, np.sin(a)); c = at((T_REAR, T_FRONT)[i], RISE) + d * END; fw, dn = vec(-1, 0, 0), np.array([0, 0, -1.0])
    w = lambda s, z, y: np.array([-s, y0 + y, z]); zb = foot_z(SLOT_S); R = (42.0, 47.0)[i]; q, e = (c, d), vec(-1, 0, 0)
    nodes = [q]
    if i: nodes.append((at(-16, 37.2, 11.4), fw))                       # passes above and beside the rear elbow
    q = nodes[-1][0]; b = np.arcsin(-e[2]); y1 = (-7.5, 8.0)[i]           # then one arc down into the leg
    nodes += [(w(-q[0] - R * (1 - np.sin(b)), q[2] - R * np.cos(b), y1 if i else -9.4), dn), (w(SLOT_S, zb + 25, (-5.2, 5.2)[i]), dn), (w(SLOT_S, zb - 45, (-5.2, 5.2)[i]), dn)]
    out = [nodes[0][0]]
    for (q0, d0), (q1, d1) in zip(nodes[:-1], nodes[1:]):
        h = .37 * np.linalg.norm(q1 - q0); u = np.linspace(0, 1, m)[1:, None]
        out += list((1 - u)**3 * q0 + 3 * u * (1 - u)**2 * (q0 + h * d0) + 3 * u**2 * (1 - u) * (q1 - h * d1) + u**3 * q1)
    return np.array(out)


def bend_radius(q):
    """Smallest radius along a polyline."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]; v = np.gradient(q, s, axis=0); k = np.linalg.norm(np.gradient(v, s, axis=0), axis=1); return 1 / k[2:-2].max()


def hose(p, y0, i, foot_z):
    q = hose_path(p, y0, i, foot_z)[::6]; e = Edge.make_spline([V(c) for c in q])
    return Solid.sweep(Wire(Edge.make_circle(HOSE_OD / 2, Plane(origin=e @ 0, z_dir=e % 0))), path=e)


if __name__ == "__main__":
    from parts import FRONT, NECK_Y, SPACERS, foot_z
    from mechanism import pose, theta_at, C_, FLAP_CLOSED
    from params import pin_to_pin
    from scipy.interpolate import CubicSpline
    f = np.array(FRONT); f = CubicSpline(np.r_[0, np.cumsum(np.hypot(*np.diff(f, axis=0).T))], f)(np.linspace(0, 700, 900)); dist = lambda q, r: np.linalg.norm(q[:, None] - r[None], axis=2)
    for name, th in (("closed", FLAP_CLOSED), ("open", theta_at(pin_to_pin(C_) + C_["stroke"]))):
        p = pose(th); at, vec, L = frame(p, 0.0); q = [hose_path(p, 0.0, i, foot_z) for i in (0, 1)]; r = HOSE_OD / 2
        sz = [np.c_[-k[:, 0], k[:, 2]] for k in q]; a = np.radians(CLOCK[0]); ce = at(T_REAR, RISE); de = vec(-np.cos(a), 0, np.sin(a)); ends = ce + np.linspace(0, END, 60)[:, None] * de
        print(f"{name}: pin to pin {L:.1f} | bend radius rear {bend_radius(q[0]):.0f}, front {bend_radius(q[1]):.0f} (limit {HOSE_R:.0f}) | hose to hose {dist(*q).min() - 2 * r:.1f} | front hose to rear fitting {dist(q[1], ends).min() - r - 7.15:.1f}")
        print("   to plates", [round(18 - abs(k[:, 1]).max() - r, 1) for k in q], "| to neck's front edge", [round(dist(k, f).min() - r, 1) for k in sz], "(fairing lip takes 3) | to spacers", [[round(np.hypot(*(k - s).T).min() - r - 6, 1) for s in SPACERS] for k in sz])
        fe = at(T_FRONT, RISE); print("   front elbow to spacers", [round(np.hypot(-fe[0] - s[0], fe[2] - s[1]) - 14, 1) for s in SPACERS])
