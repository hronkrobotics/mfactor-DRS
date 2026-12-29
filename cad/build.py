"""Write every file needed to make the wing, and check each one after it is written.

    python build.py            -> ../exports/{stl,dxf,step}, ../exports/parts.csv
"""
import csv, json, sys, time
from collections import OrderedDict
import ezdxf, trimesh
from ezdxf import path as dxfpath
from build123d import Color, ExportDXF, Unit, export_step
from shapely.geometry import Polygon
from assembly import *
from view import tess

OUT = H.parent / "exports"; BED = (780, 780, 980)
slug = lambda n: "".join(c if c.isalnum() else "_" for c in n).strip("_").replace("__", "_")


def stl(q):
    """Turn a printed part so `up` points up, sit it on the bed, centre it, and export."""
    v, t = tess(q.shape, 0.01, 0.05); up = np.array(q.up, float)
    M = trimesh.geometry.align_vectors(up, [0, 0, 1])[:3, :3]; m = trimesh.Trimesh(v @ M.T, t); m.merge_vertices(digits_vertex=5)
    a = np.radians(0 if m.extents[0] >= m.extents[1] else 90); m.apply_transform(trimesh.transformations.rotation_matrix(a, [0, 0, 1]))
    m.apply_translation([-m.bounds[:, 0].mean(), -m.bounds[:, 1].mean(), -m.bounds[0, 2]]); f = OUT / "stl" / f"{slug(q.name)}.stl"; m.export(f)
    r = trimesh.load(f); bad = []
    if not r.is_watertight: bad.append("not watertight")
    if np.any(r.extents > BED): bad.append(f"too big {r.extents.round()}")
    if abs(r.volume / q.shape.volume - 1) > 0.01: bad.append(f"volume {r.volume:.0f} vs CAD {q.shape.volume:.0f}")
    foot = r.area_faces[(r.face_normals[:, 2] < -.999) & (r.triangles_center[:, 2] < .05)].sum() / 100
    if foot < 3: bad.append(f"only {foot:.1f} cm2 on the bed")
    return f.name, r.extents.round(1).tolist(), round(float(foot), 1), bad


def dxf(q, thick):
    """Flat outline of a plate part, checked by reading the file back and comparing area with the solid."""
    f = min((k for k in q.shape.faces() if k.geom_type.name == "PLANE" and abs(k.normal_at().Y) > .999), key=lambda k: k.center().Y)
    flat = f.moved(Plane(origin=f.center(), x_dir=(-1, 0, 0), z_dir=(0, 1, 0)).location.inverse()); p = OUT / "dxf" / f"{slug(q.name)}_{thick:g}mm.dxf"
    e = ExportDXF(unit=Unit.MM); e.add_shape(flat); e.write(str(p))
    ms = ezdxf.readfile(p).modelspace(); loops = _loops(ms)
    loops.sort(key=lambda g: -g.area); area = loops[0].area - sum(g.area for g in loops[1:]); want = q.shape.volume / thick
    b = loops[0].bounds; bad = [] if abs(area / want - 1) < .003 else [f"area {area:.0f} vs {want:.0f}"]
    return p.name, [round(b[2] - b[0], 1), round(b[3] - b[1], 1), thick], len(loops) - 1, bad


def _loops(ms):
    """Join the drawing's lines, arcs and splines end to end into closed loops."""
    segs = []
    for e in ms:
        w = np.array([(v.x, v.y) for v in dxfpath.make_path(e).flattening(.01)]); segs.append(w)
    out = []
    while segs:
        w = segs.pop()
        while np.hypot(*(w[0] - w[-1])) > .02:
            i, fl_ = next((i, np.hypot(*(s[-1] - w[-1])) < .02) for i, s in enumerate(segs) if min(np.hypot(*(s[0] - w[-1])), np.hypot(*(s[-1] - w[-1]))) < .02)
            s = segs.pop(i); w = np.vstack([w, (s[::-1] if fl_ else s)[1:]])
        out.append(Polygon(w))
    return out


def main():
    t0 = time.time(); [(OUT / d).mkdir(parents=True, exist_ok=True) for d in ("stl", "dxf", "step")]
    closed = parts(FLAP_CLOSED); rows, problems, mass = [], [], {}
    for q in closed:
        g = q.shape.volume / 1000 * (q.density or RHO[q.material]); mass[q.kind, q.material] = mass.get((q.kind, q.material), 0) + g; bad = []
        row = OrderedDict(part=q.name, made=q.kind, material=q.material, grams=round(g), file="", size_mm="", note="")
        if q.kind == "print":
            row["file"], sz, foot, bad = stl(q); row["size_mm"] = "x".join(map(str, sz)); row["note"] = f"{foot} cm2 on the bed; about {q.shape.volume / 12 / 3600:.1f} h at 12 mm3/s"
        elif q.kind == "plate" and q.name.endswith((" L", " A L", " B L")) and "Link B" not in q.name and "outer" not in q.name:
            b = q.shape.bounding_box(); th = round(b.max.Y - b.min.Y, 2); row["file"], sz, n, bad = dxf(q, th); row["size_mm"] = "x".join(map(str, sz)); row["note"] = f"{n} holes"
        rows.append(row); problems += [f"{q.name}: {b}" for b in bad]
    with open(OUT / "parts.csv", "w", newline="", encoding="utf-8") as f: w = csv.DictWriter(f, rows[0]); w.writeheader(); w.writerows(rows)
    print("files", round(time.time() - t0), "s")
    for name, th in (("closed", FLAP_CLOSED), ("open", theta_at(pin_to_pin(C_) + C_["stroke"]))):
        kids = []
        for q in (closed if name == "closed" else parts(th)): s = q.shape; s.label = q.name; s.color = Color(*q.color); kids.append(s)
        export_step(Compound(label=f"DRS wing, flap {name}", children=kids), str(OUT / "step" / f"DRS_wing_{name}.step"))
    for k, g in mass.items(): print(k, round(g / 1000, 2), "kg")
    print("total", round(sum(mass.values()) / 1000, 2), "kg;", len(problems), "problems", problems, round(time.time() - t0), "s")


if __name__ == "__main__": main()
