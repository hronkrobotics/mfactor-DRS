"""Collision check through the whole flap sweep (one process per flap angle), plus part validity and closest approaches."""
import itertools, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np, trimesh
from manifold3d import Manifold, Mesh, OpType
from assembly import *
from view import tess

NEAR = ("Flap centre", "Flap outer L", "C-crank L", "Link A L", "SMC CHMC20-25 cylinder L", "Fork head DIN 71752 8x16 M8 L", "Elbow, cap end, opens L", "Elbow, rod end, closes L", "Hose -4, cap end, opens L", "Hose -4, rod end, closes L")
JOINED = {"SMC CHMC20-25 cylinder L": ("Cylinder pin", "Clevis spacer"), "C-crank L": ("Closed stop",)}      # meant to touch


def man(shape, tol=0.08):
    out = Manifold()
    for s in shape.solids():
        v, t = tess(s, tol, .15); m = trimesh.Trimesh(v, t); m.merge_vertices(digits_vertex=5)
        k = Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
        if k.status().name != "NoError": raise RuntimeError(f"{k.status()}")
        out = out + k
    return out


def one(job):
    th, ends = job; ps = [q for q in parts(th) if not q.name.endswith(" R")]; bad = [f"INVALID {q.name}" for q in ps if not q.shape.is_valid]; m = {}
    for q in ps:
        try: m[q.name] = (man(q.shape), q.moves or ("pin" if "bolt 8" in q.name else ""))
        except RuntimeError as e: bad.append(f"MESH {q.name}: {e}")
    hit = []
    for a, b in itertools.combinations(m, 2):
        (ma, xa), (mb, xb) = m[a], m[b]
        if th < FLAP_CLOSED - .1 and not xa and not xb: continue                # two fixed parts: once is enough
        A, B = np.array(ma.bounding_box()), np.array(mb.bounding_box())
        if np.any(A[:3] > B[3:]) or np.any(B[:3] > A[3:]): continue
        v = (ma ^ mb).volume()
        if v > 2.0: hit.append((a, b, round(float(th), 1), round(v, 1)))
    gaps = []
    for n in NEAR if ends else ():
        fixed = [k for o, (k, x) in m.items() if not x and not any(o.startswith(j) for j in JOINED.get(n, ()))]
        gaps.append((n, round(m[n][0].min_gap(Manifold.batch_boolean(fixed, OpType.Add), 30), 1)))
    if ends:
        for a, b in (("Hose -4, cap end, opens L", "Hose -4, rod end, closes L"), ("Hose -4, rod end, closes L", "Elbow, cap end, opens L"), ("Hose -4, rod end, closes L", "SMC CHMC20-25 cylinder L")): gaps.append((f"{a} <> {b}", round(m[a][0].min_gap(m[b][0], 30), 1)))
    return th, bad, hit, gaps


if __name__ == "__main__":
    t0 = time.time(); top = theta_at(pin_to_pin(C_) + C_["stroke"]); ths = np.linspace(FLAP_CLOSED, top, 7); base()      # draw once, then every process reads it
    with ProcessPoolExecutor(7) as ex: res = list(ex.map(one, [(t, i in (0, 6)) for i, t in enumerate(ths)]))
    for x in sorted({b for r in res for b in r[1]}): print(x)
    worst = {}
    for r in res:
        for a, b, th, v in r[2]: worst.setdefault((a, b), []).append((th, v))
    for k, v in worst.items(): print("overlap mm3:", k, v)
    print("no overlaps at any of the 7 flap angles" if not worst else f"{len(worst)} overlapping pairs", f"({time.time() - t0:.0f} s)")
    for r in (res[0], res[-1]):
        for n, g in r[3]: print(f"  flap {r[0]:4.1f}: {n:58s} {'>= 30' if g >= 30 else g} mm" + ("" if "<>" in n else " to the nearest fixed part"))
