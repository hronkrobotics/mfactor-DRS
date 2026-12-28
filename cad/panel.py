"""2D vortex-panel check of the two-element wing: lift share, flap hinge moment and where the flap load acts.

Linear-strength vortex panels (Katz & Plotkin), inviscid. Good for the direction and size of the flap hinge moment;
it over-predicts lift once a real flap starts to separate, which is on the safe side for actuator sizing.
"""
import numpy as np


def solve(elements, alpha=0.0):
    """elements: list of closed outlines (TE -> ... -> TE), flow left to right. Returns per element (Cp mid, mid pts, normals, len)."""
    els = []
    for p in elements:
        p = np.asarray(p, float)
        c = p - p.mean(0); n = np.roll(c, -1, axis=0)     # include the closing edge, or a blunt outline far from 0 flips
        area = 0.5 * np.sum(c[:, 0] * n[:, 1] - n[:, 0] * c[:, 1])
        els.append(p[::-1] if area > 0 else p)          # clockwise: TE -> lower -> LE -> upper
    P1 = np.vstack([p[:-1] for p in els]); P2 = np.vstack([p[1:] for p in els])
    npan = [len(p) - 1 for p in els]; N = sum(npan); M = N + len(els)
    d = P2 - P1; L = np.hypot(*d.T); th = np.arctan2(d[:, 1], d[:, 0])
    tan = np.c_[np.cos(th), np.sin(th)]; nor = np.c_[-np.sin(th), np.cos(th)]
    mid = 0.5 * (P1 + P2)
    # induced velocity of panel j (gamma linear from a at node1 to b at node2) at mid i
    dx = mid[:, None] - P1[None]
    X = (dx * tan[None]).sum(-1); Z = (dx * nor[None]).sum(-1)
    r1 = np.hypot(X, Z); r2 = np.hypot(X - L, Z)
    t1 = np.arctan2(Z, X); t2 = np.arctan2(Z, X - L)
    i = np.arange(N); dth = t2 - t1; dth[i, i] = np.pi; lr = np.log(r2 / r1); lr[i, i] = 0
    Zs = Z.copy(); Zs[i, i] = 0
    ub = (Zs * lr + X * dth) / (2 * np.pi * L); ua = -(Zs * lr + X * dth - L * dth) / (2 * np.pi * L)
    wb = (X * lr + L - Zs * dth) / (2 * np.pi * L)
    wa = (-(X * lr + L - Zs * dth) + L * lr) / (2 * np.pi * L)
    Va = ua[..., None] * tan[None] + wa[..., None] * nor[None]; Vb = ub[..., None] * tan[None] + wb[..., None] * nor[None]
    A = np.zeros((M, M)); B = np.zeros((N, M, 2)); rhs = np.zeros(M); V0 = np.array([np.cos(alpha), np.sin(alpha)])
    k = 0; g = 0
    for e, n in enumerate(npan):
        for j in range(n):
            B[:, g + j] += Va[:, k + j]; B[:, g + j + 1] += Vb[:, k + j]
        A[N + e, g] = 1; A[N + e, g + n] = 1
        k += n; g += n + 1
    A[:N] = np.einsum("imk,ik->im", B, nor); rhs[:N] = -nor @ V0
    gam = np.linalg.solve(A, rhs)
    V = np.einsum("imk,m->ik", B, gam) + V0
    vt = (V * tan).sum(1); cp = 1 - vt**2
    out = []; k = 0
    for n in npan:
        sl = slice(k, k + n); out.append((cp[sl], mid[sl], nor[sl], L[sl])); k += n
    return out


def loads(res, ref):
    """Force coefficient vector per unit q and span (mm of chord) and moment about ref (counter-clockwise +)."""
    cp, m, n, L = res
    f = -cp[:, None] * n * L[:, None]
    r = m - ref
    return f.sum(0), (r[:, 0] * f[:, 1] - r[:, 1] * f[:, 0]).sum()


if __name__ == "__main__":
    from airfoil import section, place
    # sanity check: symmetric section at 5 deg should give a lift slope close to 2*pi*(1+0.77t)
    p = section(1.0, 1e-9, 0.4, 0.12, te=0.0, n=80)
    r = solve([p], np.radians(5))
    f, m = loads(r[0], np.array([0.25, 0]))
    cl = -f[0] * np.sin(np.radians(5)) + f[1] * np.cos(np.radians(5)); cd = f[0] * np.cos(np.radians(5)) + f[1] * np.sin(np.radians(5))
    print("NACA0012 at 5 deg: cl %.3f (theory ~%.3f), cd %.4f (should be ~0), cm c/4 %.4f" % (cl, 2 * np.pi * np.sin(np.radians(5)) * 1.09, cd, m))
    p = section(1.0, 0.04, 0.4, 0.12, te=0.0, n=80) * [1, -1]
    f, m = loads(solve([p], 0)[0], np.array([0.25, 0])); print("NACA4412 at 0 deg: cl %.3f (theory ~0.50), cm %.3f (theory ~ -0.10)" % (f[1], m))
    a = section(1.0, 0.055, 0.4, 0.135, te=0.016); f1, _ = loads(solve([a], 0)[0], np.zeros(2))
    f2, _ = loads(solve([a + [4300, 1200]], 0)[0], np.zeros(2)); print("same section moved far from the origin: force %s vs %s" % (f1.round(4), f2.round(4)))
    f3 = [loads(r, np.zeros(2))[0].round(3) for r in solve([a, a + [5000, 0]], 0)]; print("two sections far apart, each alone:", f3)
