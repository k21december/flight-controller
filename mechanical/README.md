# Frame (Onshape), Rev B

A 3-inch, 2S quadcopter frame for the 36 × 36 mm Rev B flight controller. It's a parametric Onshape Part Studio, built entirely through the REST API from `mechanical/onshape/frame.py`, so the CAD is reproducible from git. Rev A (the 254.6 mm frame for the 84 × 124 mm board) is in the same Onshape document as the named version **`Rev A`** (id `e936edcd4cfffb44f9b4fa46`, also in `onshape/doc.json`), and in git at tag `rev-a`.

Nothing here has been built, weighed or flown. Geometry numbers come from Onshape. Masses of bought parts are catalogue values or estimates, and each one is flagged as such.

![Rev B iso](frame-revb-iso.png)

## Regenerate and check

Keys come from `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY` in the environment. They are never written to disk.

```bash
cd mechanical/onshape && python3 build.py --reuse --rebuild   # wipe the Part Studio, rebuild from frame.py
cd ../.. && bash mechanical/check_revb.sh                     # gate: geometry, mass, T/W, README numbers
```

- `build.py --rebuild` deletes every feature in the Part Studio named in `doc.json`, newest first, then adds the features from `frame.py` one by one and stops at the first one that doesn't regenerate. It works in the same document, so the `Rev A` version keeps the old geometry.
- `onshape/check_revb.py` is read-only. It evaluates FeatureScript against the **regenerated solids**, not the variables that drove them. It writes `revb-report.json`, renders `frame-revb-iso.png` and exits 1 if any target misses. What it measures: feature errors, the `arm_length` variable, motor-axis radius (from the centre of each bolt square), the four smallest holes on every motor mount and arm, plate holes and outlines (the line edges of each plate's top face), the GPS pad's top face, prop-to-prop and prop-to-frame distances (`evDistance` between the prop-disc sketch regions and each solid), and part volumes.
- `check_revb.sh` runs the check, then confirms this README quotes the T/W and AUW exactly as in the JSON.
- `onshape/check.py` and `check-report.md` are the **Rev A** check. Its bounding-box part classifier only fits Rev A, so don't run it against the Rev B studio.

## Rev A vs Rev B

Rev B numbers are copied from `revb-report.json`. Rev A geometry is from `check-report.md`, and Rev A mass with the same 1404 motors is from `sizing-study.md` §1, so both columns use 245 gf per motor.

| | Rev A | Rev B |
|---|---|---|
| `arm_length` (centre to motor axis) | 127.3 mm | **75.0 mm** (measured axes at ±53.03, ±53.03) |
| Wheelbase (diagonal motor to motor) | 254.6 mm | **150.0 mm** |
| Top plate | 140 × 108 mm, 14 mm chamfer | **56.0 × 56.0 mm**, 14 mm chamfer |
| Bottom plate | 140 × 108 mm, 14 mm chamfer | **90.0 × 64.0 mm**, 12 mm chamfer |
| FC mounting | M2 holes for the 84 × 124 board | **four 3.2 mm holes at (±15.25, ±15.25)** in both plates (30.5 stack, M3) |
| Motor pattern | 12 mm square, M2 (1507 class) | **9.0 mm square, four 2.2 mm holes** (EMAX ECO Micro 1404), 5 mm shaft hole |
| Prop-to-prop gap (3-inch discs, 76.2 mm) | 103.83 mm | **29.87 mm** |
| Prop-to-frame, 3D minimum | 14.55 mm (top plate) | **11.53 mm** (top plate: 9.0 mm vertical, about 7.2 mm in plan) |
| GPS | patch on the mast, NEO-M8N on the board | **30.0 × 30.0 mm pad at Z = 94.0 mm**, 65.0 mm above the top plate, mast at X = −15 |
| Frame (Onshape volumes × density) | 147.2 g | **76.3 g** |
| Bought parts | 192.4 g | **157.4 g** |
| **AUW** | 339.6 g | **233.6 g** |
| Total thrust | 980 gf | **980 gf** |
| **T/W** | 2.89 | **4.19** |

### Rev B mass breakdown

| Item | Qty | Mass (g) | Basis |
|---|---|---|---|
| Arms, CF 3K 4 mm (12.67 cm³, 1.55 g/cm³) | 4 | 19.6 | measured volume |
| Bottom plate, CF 2 mm (10.69 cm³) | 1 | 16.6 | measured volume |
| Top plate, CF 2 mm (5.39 cm³) | 1 | 8.4 | measured volume |
| Battery tray, PETG (12.03 cm³, 1.27) | 1 | 15.3 | measured volume |
| GPS mast, PETG (7.18 cm³) | 1 | 9.1 | measured volume |
| Stack columns, Al 6061 Ø5 × 25 (1.47 cm³, 2.70) | 4 | 4.0 | measured volume |
| Motor mounts, TPU 95A (2.76 cm³, 1.21) | 4 | 3.3 | measured volume |
| **Frame** | | **76.3** | |
| Motors, EMAX ECO Micro 1404 6000KV, 8.6 g | 4 | 34.4 | catalogue |
| Motor leads, 100 mm 28 AWG | 4 | 2.0 | estimate |
| Flight controller Rev B, populated | 1 | 10.0 | estimate |
| GPS mast module, NEO-M8N + 25 mm patch | 1 | 12.0 | estimate |
| Props, Gemfan WinDancer 3028, 1.49 g | 4 | 6.0 | catalogue |
| 4-in-1 ESC, 30.5 mm | 1 | 8.0 | estimate |
| LiPo 2S 1000 mAh, ≥ 45C | 1 | 60.0 | estimate (listed packs span 44–66 g) |
| Hardware, wiring, strap, XT30 | | 25.0 | estimate |
| **AUW** | | **233.6** | |

"Measured volume" means the Onshape solid's volume times a handbook density. Printed parts are counted at 100 % infill, which is an upper bound. 117.0 g of the AUW is estimates.

### Thrust and T/W

**T/W = 4 × 245 gf / 233.6 g = 4.19.**

The 245 gf comes from EMAX's own table for the **ECO Micro 1404 6000KV on a Gemfan 3028 3-blade prop, 8 V, 100 % throttle, static bench** (10.9 A). It's the only manufacturer 2S table for a 1404 on a 3-inch prop I found. Source and the motors I rejected are in `sizing-study.md` §1. It is static thrust at full charge. In flight, with the pack sagging toward 7 V, real thrust will be lower.

**Sensitivity:** if the estimated masses come in 15 g heavier (248.6 g AUW), T/W is **3.94**. Even if every estimate doubled (350.6 g), T/W would be 2.80, still above the 2.0 gate.

## Design choices

| Choice | Why | Rejected alternative |
|---|---|---|
| **`arm_length` 75 mm (150 mm wheelbase)** | The top plate sets the minimum. 3-inch discs then clear each other by 29.87 mm and the top plate by 11.53 mm in 3D. Shorter arms mean less mass and inertia, so the quad responds faster. | 127.3 mm (Rev A): sized for the 84 × 124 board, and 70 g heavier. About 70 mm (140 mm wheelbase): the prop gap drops to about 23 mm and the plan clearance to the top plate to about 2 mm. |
| **Stack holes double as the frame standoffs** | One set of four M3 columns carries the top plate and the stack, so there are no extra corner standoffs out near the prop discs. The model shows each column as a Ø5 × 25 mm aluminium cylinder (an upper bound on mass). In the real build it's an M3 through-bolt with spacers, and the ESC and FC sit on grommets between them. | Separate corner standoffs at about 49 mm (Rev A style): they'd sit inside the prop discs on a 150 mm frame. |
| **Top plate 56 × 56 mm, 14 mm chamfer, no window** | Covers the 36 mm board with 10 mm margin all round. The chamfer pulls the corner back to 29.7 mm radius on the diagonal, which is what gives the prop clearance. | Rev A's 50 × 40 USB window: it would leave almost no plate. USB is reachable from the side, between the plates. |
| **Bottom plate 90 × 64 mm** (study said 90 × 56) | The outer arm bolt at 38 mm radius sits at (26.9, 26.9) and needs plate around it. The hole edge reaches Y = 28.5 mm, so a 56 mm plate (edge at 28) would cut through it. At 64 mm wide there's 3.5 mm of material outside the hole. That costs about 1.9 g more than the study's plate. | 90 × 56 (the hole breaks out of the edge). Moving both arm bolts inward (the first bolt would then need the arm root inside the stack bolt head). |
| **Arm root 26 mm, arm bolts at 30 and 38 mm radius** | The root clears the M3 stack bolt head (21.57 + 2.75 = 24.3 mm radius) by 1.7 mm. The bolts keep Rev A's 4 mm root-to-bolt and 8 mm bolt-to-bolt spacing. | The study's 28/32/40 mm: the 40 mm bolt falls off the plate. |
| **9 × 9 mm M2 motor square, 2.2 mm holes, 5 mm shaft hole, on both the motor mount and the arm** | It's the EMAX ECO Micro 1404 pattern. 2.2 mm is M2 clearance. The arm carries the same holes, so the motor screws pass through both. The check measures both. | Rev A's 12 mm square: it's for 1507 motors and doesn't fit a 1404. |
| **Battery tray under the arms, on four 4 mm printed bosses** | On the shorter arms the roots now cross the 90 × 44 tray footprint at the arm plane. The tray drops 4 mm to sit below the arms, and the bosses fill the gap at the tray bolts, which sit 15.6 mm off the arm axes. | Same tray at the arm plane (it would intersect all four arms). A top-mounted battery (it fights the GPS mast for the top plate). |
| **GPS mast at X = −15, 12 × 20 mm flange, 30 × 30 mm pad, 60 mm post** | Inboard so it fits the 56 mm top plate between the rear stack bolts (2 mm to their nuts). The pad fits a roughly 25 × 25 mm NEO-M8N mast module with margin. 65 mm above the top plate keeps the patch clear of the motor wiring and the ESP32 radio. The post height is carried over from Rev A and hasn't been optimised. | Mast at the plate centre: its flange bolts would land right over the FC. A shorter post: less leverage in a crash, but closer to the noise sources. That's untested either way. |
| **Rebuild in the same document, after an Onshape version** | Versions are read-only, so `Rev A` stays exactly as built, and the document id in `doc.json` and the README links doesn't change. | A new document for Rev B (two ids to track, and Rev A would be cut off from the history). Editing features in place (more code, and the result is the same). |
| **Check measures solids, not variables** | If a sketch constraint were wrong, the variable would still say 75 mm while the hole landed elsewhere. Measuring the B-rep catches that. | Reading the variable table only. |

## Not done

- No structural, vibration or crash check of the arms. The 75 mm, 4 mm CF arm is short, so its stiffness is probably fine, but I haven't computed it.
- I haven't checked the stack height: the ESC, FC and grommets have to fit in 25 mm under the top plate.
- No motor, prop or battery is modelled as a solid. Prop clearance uses 76.2 mm discs at the hub plane (Z = 18 mm).
- `VehicleConfig.thrust_max_n = 4.2f` (`include/fc/config.hpp`) is still the old assumption. Against 245 gf (2.40 N) it's optimistic. I didn't change it.
- None of the parts have been picked or ordered, and none were weighed.
