# mfactor-DRS

A hydraulic drag-reduction (DRS) rear wing for the Scion FR-S / Toyota 86 (ZN6), drawn to sit above a Pandem v3.5 ducktail.
Swan necks bolt to the trunk lid, a fixed main plane hangs from them, and a small hydraulic cylinder hidden inside each neck
turns a C-shaped crank that lifts the nose of the flap.

![Wing on the car](docs/car_closed.png)

| Flap closed (38°, downforce) | Flap open (11°, low drag) |
|---|---|
| ![closed](docs/side_closed.png) | ![open](docs/side_open.png) |

**Status: CAD and calculations only. Nothing has been built or tested. Read [Not proven yet](#not-proven-yet) before cutting metal.**

## How it works

- Cylinder pushes 25 mm → crank turns 61° → link pulls the flap nose up → flap swings from 38° to about 11° around a pivot at the tail of the neck.
- The linkage is almost straight when closed, so air load on the flap goes into the crank pivot, not the cylinder.
- Air always pushes the flap **closed**. That is why "open" stops at 11°: below about 5° the calculated air load reverses and would hold it open.
- An eccentric bush on the closed stop sets the closed angle.

| | |
|---|---|
| Span / chord | 1500 mm / 245 mm main + 125 mm flap |
| Mass | about 13.8 kg complete (7.1 kg printed if solid, 6.7 kg metal and hydraulics), without hoses, fluid and lid backing plates |
| Force needed to open at 230 km/h | 438 N per cylinder |
| Force available at 2.0 MPa (290 psi) | 628 N per cylinder: **1.44x margin** |
| Oil per stroke | 16 mL for both cylinders |
| Tightest moving clearance | 2.8 mm (crank to neck hardware, open) |
| Hole error of ±0.15 mm | open angle lands between 9.9° and 12.0°, never jams (400 random builds) |

## Hydraulics

A **1994-2004 Mustang convertible-top pump** in the trunk and two **SMC CHMC20-25** cylinders in the necks.

Why this pair: the pump is a self-contained 12 V unit (motor, pump and tank) with two wires. Swap polarity and it runs the other way,
so there are no valves to buy or control. It is sold at [300-325 psi](https://www.cjponyparts.com/convertible-top-hydraulic-motor-assembly-1994-2004/p/CTM1/).
Original top cylinders are far too long to hide in a neck, so the wing uses short industrial ones rated for
[3.5 MPa (500 psi)](https://content2.smcetech.com/pdf/HC-A_EU.pdf). Pneumatic cylinders stop near 145 psi and would need a compressor and tank.

```
              12 V battery ── 30 A fuse ── 2 relays (polarity swap) ── pump, trunk
                                                                       │      │
                                                                 port A│      │port B
                                         left cylinder  cap end ───────┤      ├─────── rod end   left cylinder
                                         right cylinder cap end ───────┘      └─────── rod end   right cylinder
```

- Two hoses go through one 20 mm hole in each foot pad, then up between the neck plates. Both cylinders are in parallel; the one-piece flap spar keeps them together.
- Control: two 40 A changeover relays and a momentary up/down switch. A timer must cut the pump after the stroke, so it never runs stalled. Wire the brake-light signal to force "close".
- Fluid: whatever the pump maker specifies. Check it suits the cylinder seals (SMC specifies mineral hydraulic oil).

## Parts to buy

| Part | Qty | Price seen (Dec 2026) |
|---|---|---|
| 1994-2004 Mustang top pump | 1 | about $74 (eBay) to [$295](https://www.vividracing.com/acp-convertible-top-hydraulic-motor-pump-fmem001b-for-ford-mustang-19942004-p-153394744.html) |
| SMC CHMC20-25, 20 mm bore, 25 mm stroke, rear clevis | 2 | about [$77-97 each](https://www.motion.com/products/sku/10046798) for the series; ask for a quote on this exact part |
| Fork head M8 x 1.25, 8 mm pin, 16 mm arm | 2 | not priced |
| 6061-T6 tube, 1500 mm: 1 in x 0.125 in wall, 5/8 in x 0.065 in wall, 1/2 in x 0.065 in wall | 1 each | not priced |
| 6061 angle 40 x 40 x 5, 178 mm long | 4 | not priced |
| Torsion spring, 3 mm wire, about 27 mm outside, 4 coils | 4 | not priced |
| 10 mm and 8 mm shoulder bolts, bronze flanged bushes, M8 lid bolts | set | not priced |
| Hose, Rc 1/8 fittings, relays, fuse, wiring | set | not priced |

## Parts to make

`exports/parts.csv` lists every part with mass, size and file.

- **`exports/stl`**: 16 printed parts, already turned for printing. The tallest is 592 mm, so they need a big printer (drawn for an 800 x 800 x 1000 mm OrangeStorm Giga).
  Wing segments stand on end so the airfoil prints as clean walls: 0.8 mm nozzle, 3 walls, 0 % infill, PET-CF. Print fairings, endplates and pads with 4 walls and 30 % infill or more.
- **`exports/dxf`**: 5 plate shapes for laser or waterjet cutting.

| File | Material | Qty |
|---|---|---|
| `Neck_plate_inner_L_6mm` | 6061-T6, 6 mm | 4 (all identical) |
| `Flap_rib_L_8mm` | 6061-T6, 8 mm | 2 |
| `Flap_end_rib_L_4mm` | 6061-T6, 4 mm | 2 |
| `C_crank_L_8mm` | 7075-T6, 8 mm | 2 |
| `Link_A_L_4mm` | 7075-T6, 4 mm | 4 |

- **`exports/step`**: whole wing, flap closed and open.

Plastic never carries the main loads: the neck plates run down through the main plane as its ribs, and the flap's hinge and drive pins sit in metal ribs.

## Assembly order

1. Bolt the two neck plates together with spacers, cylinder, crank, links and stop between them. Move it by hand through the full stroke.
2. Slide the main-plane segments and necks onto the front and rear spars: outer, neck, centre, neck, outer. The 36 mm infill pieces go between each pair of neck plates. Bond the segments to the spars.
3. Do the same with the flap and its spar, fit the pivots and springs, then the endplates (they carry the outer flap hinges).
4. Set the closed angle with the eccentric bush so the cylinder still has about 1.5 mm of travel left.
5. Bench test and bleed the hydraulics before it goes on the car.
6. Fit pads on the lid with a 2 mm rubber sheet under each, drill, and bolt through a backing plate inside the lid.

## Not proven yet

- **Trunk lid strength.** At 230 km/h the design load is about 3.3 kN (330 kg) on the lid, and the front foot bolts see about 2.4 kN. The real lid has not been checked. It needs backing plates and probably a brace to the hinges or latch. At 120 km/h the load is about 0.9 kN.
- **Closing with no power.** The springs alone give about half the force needed to push the cylinder shut when parked. Above roughly 100 km/h air closes it. Otherwise the pump has to.
- **Pump flow and size.** No published figures found. Measure the pump before planning the trunk space, and time a stroke on the bench. Also check whether it holds pressure with the motor off.
- **Lid springs.** They may not hold the trunk up with 14 kg added.
- **Trunk opening.** The wing clears the rear glass and roof past 90° for every hinge position tried, but the real hinge was not in the car model.
- **Lid shape.** The pads follow a car model whose left and right sides differ by up to 2.4 mm. Print one pad and try it first.
- **Aero.** Loads come from a 2D panel method checked against published airfoils. It ignores drag, stall and the car's wake, so treat loads as upper estimates and drag savings as unknown.
- **Strength.** Hand calculations only (spars about 1.5x yield at 230 km/h). No FEA and no fatigue check.
- **Road and track rules.** Moving wings are banned or restricted in some places and classes. Check yours.

## Rebuild the CAD

```
python -m venv .venv
.venv/Scripts/pip install -r requirements.txt
cd cad
python check.py        # collisions through the whole flap sweep
python lid_open.py     # trunk opening clearance
python mechanism.py    # forces, clearances, hole-error study
python build.py        # writes and checks everything in exports/
```

All dimensions are in `cad/params.py`; the linkage pins are in `cad/linkage.json` (found by `cad/linkage.py`). Coordinates: X forward, Y left, Z up, mm, zero at the car model's origin.
`cad/lid.py`, `cad/lid.json` and the on-car pictures come from a car model that is not in this repo.
