"""Collision check through the whole flap sweep, plus trunk-opening clearance and part validity."""
import sys, time, itertools
import numpy as np, trimesh
from manifold3d import Manifold, Mesh
from assembly import *
from view import tess
CACHE = H / "cache"


def man(shape, tol=0.08):
    out = Manifold()
    for s in shape.solids():
        v, t = tess(s, tol, .15); m = trimesh.Trimesh(v, t); m.merge_vertices(digits_vertex=5)
        k = Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
        if k.status().name != "NoError": raise RuntimeError(k.status())
        out = out + k
    return out


def main():
    t0 = time.time(); top = theta_at(pin_to_pin(C_) + C_["stroke"]); cache, worst, bad = {}, {}, 0
    for th in np.linspace(FLAP_CLOSED, top, 7):
        ps = [q for q in parts(th) if not q.name.endswith(" R")]
        for q in ps:
            if q.moves or q.name not in cache or "bolt 8" in q.name: cache[q.name] = (man(q.shape), q.moves or ("pin" if "bolt 8" in q.name else ""))
            if not q.shape.is_valid: print("INVALID", q.name)
        for a, b in itertools.combinations([q.name for q in ps], 2):
            (ma, xa), (mb, xb) = cache[a], cache[b]
            if th < FLAP_CLOSED - .1 and not xa and not xb: continue            # two fixed parts: once is enough
            A, B = np.array(ma.bounding_box()), np.array(mb.bounding_box())
            if np.any(A[:3] > B[3:]) or np.any(B[:3] > A[3:]): continue
            v = (ma ^ mb).volume()
            if v > 2.0: worst.setdefault((a, b), []).append((round(float(th), 1), round(v, 1)))
    for k, v in worst.items(): print("overlap mm3:", k, v)
    print("no overlaps through the sweep" if not worst else f"{len(worst)} overlapping pairs", f"({time.time() - t0:.0f} s)")
    # nearest approach of the flap to everything fixed, open and closed
    fixed = Manifold.batch_boolean([m for n, (m, x) in cache.items() if not x and "bolt" not in n and "pivot" not in n and "spring" not in n.lower()], __import__("manifold3d").OpType.Add)
    for th in (FLAP_CLOSED, top):
        for q in parts(th):
            if q.name in ("Flap centre", "Flap outer L", "C-crank L", "Link A L", "Fork head M8 (8x16) L", "SMC CHMC20-25 cylinder L"): print(f"  flap at {th:4.1f}: {q.name:28s} nearest fixed part {man(q.shape, .2).min_gap(fixed, 30):5.1f} mm")


if __name__ == "__main__": main()
