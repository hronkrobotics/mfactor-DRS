"""Put every DRS part in place on the car for any flap angle."""
import hashlib, json
from functools import lru_cache
from build123d import export_brep, import_brep, mirror
from parts import *
import hydraulics as hy

ALU, PRINT, STEEL, HYD = (0.72, 0.74, 0.77), (0.13, 0.14, 0.16), (0.55, 0.56, 0.6), (0.85, 0.33, 0.12)
BRASS, HOSE = (0.25, 0.42, 0.72), (0.62, 0.64, 0.68)
FLAPC, BODY = (0.80, 0.12, 0.12), (0.20, 0.21, 0.24)
RHO = {"6061-T6": 2.70, "PET-CF": 1.31, "TPU": 1.21, "steel": 7.85, "hose": 2.6, "7075-T6": 2.81}
frame_m = lambda q: place(np.array(q, float)[None], MAIN_LE, MAIN_AOA)[0]
SOCK_M = [(SPAR_F_P, SPAR_F / 2), (SPAR_R_P, SPAR_R / 2)]


def spin(shape, about, deg):
    """Turn a shape about a pin (axis along Y); + = counter-clockwise seen with the tail to the right."""
    return shape.rotate(Axis(v3(about, 0), (0, 1, 0)), deg)


def flip(shape): return mirror(shape, about=Plane.XZ)


@lru_cache(None)
def base():
    """`_draw()`, kept on disk (cad/cache) until any source file or dimension changes."""
    src = b"".join((H / f).read_bytes() for f in ("params.py", "airfoil.py", "mechanism.py", "hydraulics.py", "parts.py", "assembly.py", "linkage.json", "lid.json"))
    d = H / "cache" / ("base_" + hashlib.sha1(src).hexdigest()[:12]); f = d / "names.json"
    if f.exists(): return {n: import_brep(str(d / f"{n}.brep")).solids()[0] for n in json.loads(f.read_text())}
    b = _draw(); d.mkdir(parents=True, exist_ok=True)
    for n, s in b.items(): export_brep(s, str(d / f"{n}.brep"))
    f.write_text(json.dumps(list(b))); return b


def _draw():
    """Parts drawn once: fixed ones in place, flap parts at the closed angle."""
    y = NECK_Y; b = {}
    b["main_centre"] = wing_piece(main_sec, -y + NECK_OUT, y - NECK_OUT, SOCK_M, (112, 192), frame_m)
    b["main_infill"] = wing_piece(main_sec, y - GAP / 2, y + GAP / 2, SOCK_M, (112, 192), frame_m)
    b["main_outer"] = wing_piece(main_sec, y + NECK_OUT, HALF_SPAN, SOCK_M, (112, 192), frame_m)
    sf = [(fl(SPAR_FLAP_L), SPAR_FLAP / 2)]
    b["flap_centre"] = wing_piece(flap_sec, -y + RIB_T / 2, y - RIB_T / 2, sf, (72,), fl)
    b["flap_outer"] = wing_piece(flap_sec, y + RIB_T / 2, HALF_SPAN - TIP_GAP - 4, sf, (72,), fl)
    b["flap_rib"], b["flap_end_rib"] = flap_rib(y), flap_end_rib(HALF_SPAN - TIP_GAP)
    b["neck_in"], b["neck_out"] = neck_plate(y - NECK_OUT), neck_plate(y + GAP / 2)
    b["fairing_out"] = fairing(y); b["fairing_in"] = mirror(b["fairing_out"], about=Plane(origin=(0, y, 0), z_dir=(0, 1, 0)))
    b["angle_out"], b["angle_in"], b["pad"] = angle(y, 1), angle(y, -1), pad(y)
    b["endplate"] = endplate(HALF_SPAN)
    return b


def parts(theta=FLAP_CLOSED):
    b, p, y = base(), pose(theta), NECK_Y; turn = theta - FLAP_CLOSED; out = []
    add = lambda *a, **k: out.append(Part(*a, **k))
    f = lambda s: spin(s, P, turn)
    add("Main wing centre", b["main_centre"], "print", "PET-CF", BODY, up=(0, 1, 0), note="stands on end")
    add("Flap centre", f(b["flap_centre"]), "print", "PET-CF", FLAPC, "flap", up=(0, 1, 0), note="stands on end")
    add("Front spar 1 in x 0.125 in wall", tube(SPAR_F_P, SPAR_F, 19.05, -HALF_SPAN, HALF_SPAN), "buy", "6061-T6", ALU)
    add("Rear spar 5/8 in x 0.065 in wall", tube(SPAR_R_P, SPAR_R, 12.57, -HALF_SPAN, HALF_SPAN), "buy", "6061-T6", ALU)
    add("Flap spar 1/2 in x 0.065 in wall", f(tube(fl(SPAR_FLAP_L), SPAR_FLAP, 9.4, -HALF_SPAN + TIP_GAP, HALF_SPAN - TIP_GAP)), "buy", "6061-T6", ALU, "flap")
    body, ram, fork = hy.cylinder(p, y); smc = 210.0 / ((body.volume + ram.volume) / 1000)      # SMC: 0.18 kg + 0.06 kg per 50 mm; d0, d1 = pose(FLAP_CLOSED), p
    side = [("Main wing outer", b["main_outer"], "print", "PET-CF", BODY, "", (0, 1, 0)), ("Main wing infill", b["main_infill"], "print", "PET-CF", BODY, "", (0, 1, 0)),
            ("Flap outer", f(b["flap_outer"]), "print", "PET-CF", FLAPC, "flap", (0, 1, 0)), ("Endplate", b["endplate"], "print", "PET-CF", BODY, "", (0, 1, 0)),
            ("Neck plate inner", b["neck_in"], "plate", "6061-T6", ALU, "", None), ("Neck plate outer", b["neck_out"], "plate", "6061-T6", ALU, "", None),
            ("Neck fairing outer half", b["fairing_out"], "print", "PET-CF", PRINT, "", (0, 1, 0)), ("Neck fairing inner half", b["fairing_in"], "print", "PET-CF", PRINT, "", (0, -1, 0)),
            ("Lid angle outer", b["angle_out"], "buy", "6061-T6", ALU, "", None), ("Lid angle inner", b["angle_in"], "buy", "6061-T6", ALU, "", None),
            ("Lid pad", b["pad"], "print", "PET-CF", (0.05, 0.05, 0.05), "", (-FOOT_SLOPE, 0, -1)),
            ("Flap rib", f(b["flap_rib"]), "plate", "6061-T6", ALU, "flap", None), ("Flap end rib", f(b["flap_end_rib"]), "plate", "6061-T6", ALU, "flap", None),
            ("C-crank", crank(p, y), "plate", "7075-T6", STEEL, "crank", None), ("Link A", link(p, y, 1), "plate", "7075-T6", STEEL, "link", None), ("Link B", link(p, y, -1), "plate", "7075-T6", STEEL, "link", None),
            ("SMC CHMC20-25 cylinder", body, "buy", "SMC", HYD, "body", None), ("Cylinder rod and lock nut", ram, "buy", "SMC", STEEL, "rod", None), ("Fork head DIN 71752 8x16 M8", fork, "buy", "steel", STEEL, "rod", None),
            ("Torsion spring 1", spring(y + 5.5, y + 17.5), "buy", "steel", STEEL, "", None), ("Torsion spring 2", spring(y - 17.5, y - 5.5), "buy", "steel", STEEL, "", None)]
    for i, w in enumerate(("cap end, opens", "rod end, closes")):
        side.append((f"Elbow, {w}", hy.elbow(p, y, i), "buy", "steel", BRASS, "body", None)); side.append((f"Hose -4, {w}", hy.hose(p, y, i, foot_z), "buy", "hose", HOSE, "body", None))
    for n, a in (("inner", -1), ("outer", 1)): side.append((f"Clevis spacer {n}", rod(p["A"], 8, y + min(a * 8.2, a * 17.8), y + max(a * 8.2, a * 17.8)) - rod(p["A"], 5.05, y - 19, y + 19), "buy", "steel", STEEL, "", None))
    for j, s0 in enumerate(FOOT_BOLTS):
        c = np.array([-s0, y, foot_z(s0) + 26]); o = np.array([0, 1.0, 0]); up_ = np.array([0, 0, 1.0])
        side.append((f"Foot cross bolt M8 {j + 1}", hy.bar(c - o * 38, c + o * 38, 4.0) + hy.hexbar(c - o * 34.5, c - o * 29.05, 13, up_) + hy.hexbar(c + o * 29.05, c + o * 35.8, 13, up_), "buy", "steel", STEEL, "", None))
    pin = lambda n, q, r, a, b_: side.append((n, rod(q, r, y + a, y + b_), "buy", "steel", STEEL, "", None))
    pin("Crank pivot bolt 10 mm", p["O"], 5, -28, 28); pin("Flap pivot bolt 10 mm", p["P"], 5, -28, 28); pin("Cylinder pin 10 mm", p["A"], 5, -28, 28)
    pin("Crank-link bolt 8 mm", p["C"], 4, -11, 11); pin("Link-flap bolt 8 mm", p["D"], 4, -11, 11); pin("Closed stop with eccentric bush", STOP, 7, -17.8, 17.8)
    for i, q in enumerate(SPACERS): side.append((f"Neck spacer {i + 1}", rod(q, 6, y - 17.9, y + 17.9), "buy", "6061-T6", ALU, "", None))
    side.append(("Outboard flap pivot 10 mm", rod(P, 5, HALF_SPAN - 9, HALF_SPAN + 9), "buy", "steel", STEEL, "", None))
    for n, s, kind, mat, col, mv, up in side:
        d = smc if mat == "SMC" else 0.0; add(n + " L", s, kind, mat, col, mv, up=up, density=d); add(n + " R", flip(s), kind, mat, col, mv, up=(up[0], -up[1], up[2]) if up else None, density=d)
    return out


if __name__ == "__main__":
    import time
    from view import poly as _pv, tess, render
    t = time.time(); C = H / "cache"; car, kit = np.load(C / "car.npz"), np.load(C / "kit_rear.npz")
    ctx = []
    for k in car.files:
        if k.endswith("|v") and any(n in k for n in ("Trunk", "Quarter", "Roof", "Rear Bumper", "Doors")): ctx.append((_pv(car[k], car[k[:-1] + "t"]), "#C9CED6", 1.0))
    for n in ("40_Ducktail_Spoiler", "35_Rear_Over_Fender_LH", "36_Rear_Over_Fender_RH", "37_Rear_Bumper_Side_LH", "38_Rear_Bumper_Side_RH", "39_Rear_Diffuser"): ctx.append((_pv(kit[n + "_v"], kit[n + "_t"]), "#8FA3BF", 1.0))
    for name, th in (("closed", FLAP_CLOSED), ("open", theta_at(pin_to_pin(C_) + C_["stroke"]))):
        ps = parts(th); it = [(_pv(*tess(q.shape, .4, .35)), q.color, 1.0) for q in ps]
        print(name, len(it), "parts", round(time.time() - t, 1), "s", flush=True)
        render(ctx + it, C / f"car_{name}.png", (-1, .75, .5), focus=(-4000, 100, 1000), extent=1500)
        hide = ("Neck plate outer L", "Neck fairing outer half L", "Lid angle outer L", "Main wing outer L", "Main wing infill L", "Flap outer L", "Endplate L", "Flap end rib L", "Outboard flap pivot 10 mm L", "Front spar 1 in x 0.125 in wall", "Rear spar 5/8 in x 0.065 in wall", "Flap spar 1/2 in x 0.065 in wall", "Torsion spring 1 L")
        near = [m for m, q in zip(it, ps) if q.name not in hide and (q.name.endswith(" L") or "centre" in q.name)]
        lid = [(m.clip("y", origin=(0, 300.0, 0)), c, o) for m, c, o in ctx]
        render(near + [q for q in lid if q[0].n_points], C / f"side_{name}.png", (0, 1, 0), focus=(-4100, 300, 1130), extent=390)
    print(round(time.time() - t, 1), "s")
