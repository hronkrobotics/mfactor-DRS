"""README pictures. The car shots need cad/cache (your own car model); the wing-only shots don't."""
import sys
from assembly import *
from view import poly as pv_, tess, render

DOCS = H.parent / "docs"; DOCS.mkdir(exist_ok=True); C = H / "cache"
TOP = theta_at(pin_to_pin(C_) + C_["stroke"])
HIDE = ("Neck plate outer L", "Neck fairing outer half L", "Lid angle outer L", "Main wing outer L", "Main wing infill L", "Flap outer L", "Endplate L", "Flap end rib L", "Outboard flap pivot 10 mm L", "Front spar 1 in x 0.125 in wall", "Rear spar 5/8 in x 0.065 in wall", "Flap spar 1/2 in x 0.065 in wall", "Torsion spring 1 L", "Foot cross bolt M8 1 L", "Foot cross bolt M8 2 L", "Foot cross bolt M8 3 L", "Clevis spacer outer L")


def context():
    car, kit = np.load(C / "car.npz"), np.load(C / "kit_rear.npz"); out = []
    for k in car.files:
        if k.endswith("|v") and any(n in k for n in ("Trunk", "Quarter", "Roof", "Rear Bumper", "Doors")): out.append((pv_(car[k], car[k[:-1] + "t"]), "#C9CED6", 1.0))
    for n in ("40_Ducktail_Spoiler", "35_Rear_Over_Fender_LH", "36_Rear_Over_Fender_RH", "37_Rear_Bumper_Side_LH", "38_Rear_Bumper_Side_RH", "39_Rear_Diffuser"): out.append((pv_(kit[n + "_v"], kit[n + "_t"]), "#8FA3BF", 1.0))
    return out


name, th = sys.argv[1], {"closed": FLAP_CLOSED, "open": TOP}[sys.argv[1]]
ps = parts(th); it = [(pv_(*tess(q.shape, .06, .12)), q.color, 1.0) for q in ps]
near = [m for m, q in zip(it, ps) if q.name not in HIDE and (q.name.endswith(" L") or "centre" in q.name)]
render(near, DOCS / f"side_{name}.png", (0, 1, 0), focus=(-4100, 300, 1130), extent=390)
render(near, DOCS / f"hydraulics_{name}.png", (-.45, 1, .5), focus=(-4040, 300, 1175), extent=300)
render(it, DOCS / f"wing_{name}.png", (-1, .8, .55), focus=(-4090, 0, 1130), extent=950)
if (C / "car.npz").exists():
    ctx = context()
    render(ctx + it, DOCS / f"car_{name}.png", (-1, .75, .5), focus=(-4000, 100, 1000), extent=1500)
    if name == "closed":
        render(ctx + it, DOCS / "car_rear.png", (-1, 0, .06), focus=(-4000, 0, 800), extent=1250)
        render(ctx + it, DOCS / "car_side.png", (0, 1, 0), focus=(-3500, 0, 800), extent=1250)
