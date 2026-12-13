# Frame check report

Onshape document `4aacbf795433f0328a62af38`, Part Studio `2beb26334d36781c8f473eeb`, read-only check by `mechanical/onshape/check.py`. Geometry numbers come from Onshape FeatureScript evaluation. Masses of bought parts are assumptions (see table).

## 1. Prop clearances (from Onshape geometry)

Prop discs (sketch `Prop discs`, d = 76.2 mm) sit at hub plane Z = 18.00 mm, centres (±90.015, ±90.015) mm.

- **Prop-to-prop, adjacent: 103.83 mm** (centres 180.03 mm apart). Diagonal: 178.40 mm.
- **Prop-to-frame (3D minimum, any prop): 14.55 mm, to the top plate** (18 mm hub plane vs plate underside 27 mm, so 9.00 mm vertical and 11.44 mm in plan view to the chamfered corner).

| Frame part | Min 3D distance to nearest prop disc (mm) |
|---|---|
| Top plate | 14.55 |
| Standoff M3x25 | 17.70 |
| Bottom plate | 19.67 |
| Standoff M2x8 | 26.08 |
| GPS mast | 44.30 |
| Battery tray | 47.04 |
| Arm | 97.60 |
| Motor mount | 131.90 |

Excluded: each prop's own motor mount (16.00 mm straight below) and own arm (18.00 mm); the motor fills that gap.

## 2. Mass and thrust-to-weight

| Item | Qty | Volume (cm³) | Material, ρ (g/cm³) | Mass (g) |
|---|---|---|---|---|
| Bottom plate | 1 | 29.23 | CF 3K, 1.55 | 45.3 |
| Top plate | 1 | 25.36 | CF 3K, 1.55 | 39.3 |
| Arm | 4 | 16.76 | CF 3K, 1.55 | 26.0 |
| Motor mount | 4 | 2.76 | TPU 95A, 1.21 | 3.3 |
| Standoff M3x25 | 4 | 1.47 | Al 6061, 2.7 | 4.0 |
| Standoff M2x8 | 4 | 0.34 | Nylon 6/6, 1.14 | 0.4 |
| Battery tray | 1 | 15.14 | PETG, 1.27 | 19.2 |
| GPS mast | 1 | 7.64 | PETG, 1.27 | 9.7 |
| **Frame subtotal (Onshape volumes)** | 20 parts | | | **147.2** |
| Flight-controller PCB, populated (84x124x1.6 FR-4 ~31 g bare + ESP32-S3-WROOM-1, NEO-M8N, connectors) | | | assumed | 40 |
| Motors, 4x 1507 class (frame.py motor_bolt) @ 16 g | | | assumed | 64 |
| Propellers, 4x 3 in @ 2.5 g | | | assumed | 10 |
| ESC, 4-in-1 20 A (board only outputs PWM, so one is needed) | | | assumed | 8 |
| 2S LiPo, ~1000 mAh (tray is 90x44 mm) | | | assumed | 60 |
| GPS active patch antenna 25x25 mm + U.FL lead (NEO-M8N itself is on the PCB) | | | assumed | 10 |
| Hardware: M3/M2 screws and nuts (~40 pcs steel), battery strap, XT30 + wiring | | | assumed | 30 |
| **All-up weight** | | | | **369** |

Thrust: 4 x 4.2 N = 16.8 N (1713 gf), from `VehicleConfig.thrust_max_n`. **T/W = 4.64.** The sim's own `mass_kg = 0.60` would give 2.86.

## 3. GPS mast

- Body Z bounds: 29.00 to 94.00 mm; X -70.0 to -40.0, Y -15.0 to 15.0 mm.
- Top plate top face Z = 29.00 mm. Flange 29.00-32.00, post (Ø10.0) 32.00-92.00, antenna pad 92.00-94.00 mm.
- Post axis = (0.000, 0.000, -1.000), tilt 0.000° from Z, at XY (-55.00, 0.00). **Vertical: yes.** Antenna pad top is **65.00 mm above the top plate**.

## 4. Part Studio variables (editable)

| Variable | Value | Meaning |
|---|---|---|
| `#arm_length` | 127.3 mm | Frame centre to motor axis, along the arm (90 mm per axis = VehicleConfig.arm_m) |
| `#prop_d` | 3 in | Propeller diameter (3-inch class) |
| `#plate_t` | 2 mm | Top and bottom plate thickness (carbon) |
| `#standoff_h` | 25 mm | Frame standoff height between plates |
| `#arm_t` | 4 mm | Arm thickness (carbon) |
| `#arm_w` | 12 mm | Arm width |
| `#mount_d` | 22 mm | Motor mount pad diameter |
| `#mount_t` | 2 mm | Motor mount pad thickness |
| `#motor_bolt` | 12 mm | Motor bolt square, M2 (1507 class) |
| `#motor_h` | 16 mm | Motor base to prop hub plane |
| `#plate_l` | 140 mm | Plate length along X (board is 124 mm) |
| `#plate_w` | 108 mm | Plate width along Y (board is 84 mm) |
| `#board_standoff_h` | 8 mm | M2 nylon standoff under the flight controller |
| `#mast_h` | 60 mm | GPS mast post height above its flange |

Fixed in frame.py (not Onshape variables): arm-root/bolt stations 57/61/69 mm, board hole XY, tray 90x44 mm, mast flange 14x28x3 mm, post Ø10 mm, antenna pad 30x30x2 mm, top-plate window 50x40 mm, plate chamfer 14 mm.

## 5. Render

`frame-iso.png`: 1760x1320, Onshape shadedviews isometric, zoom-to-fit (pixelSize=0), parts only (shadedviews draws no planes or sketches), white background. Non-blank check: 22.3% of pixels are geometry, pixel std 43.8.
