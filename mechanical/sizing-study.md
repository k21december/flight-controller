# Sizing study: real 1404 thrust at 2S, and a 30.5 mm stack frame

Desk study only. The Onshape document and `frame.py` were not changed. Baseline numbers come from `check-report.md` (369 g AUW, 4 x 4.2 N assumed thrust, 4 x 16 g 1507 motors).

## 1. Published 2S thrust for 1404 motors on 3-inch props

I found exactly one manufacturer table with a 1404 motor tested at 2S on a 3-inch prop. Most 1404s (T-Motor F1404, BETAFPV 1404, Happymodel EX1404, MEPS 1404, EMAX E3 1404) are rated or tested at 3S to 4S only.

| Motor | KV | Rated cells | Prop | Voltage | Throttle | Current | Thrust per motor | Mass |
|---|---|---|---|---|---|---|---|---|
| **EMAX ECO Micro 1404** | 6000 | 2S | Gemfan 3028, 3-blade | 8 V | 100 % | 10.9 A (87.2 W) | **245 gf = 2.40 N** | 8.6 g (without leads) |
| EMAX ECO Micro 1404 | 6000 | 2S | EMAX AVAN mini 3 in, 3-blade | 8 V (sheet) | 100 % | over the 14 A peak rating | 253 gf = 2.48 N | 8.6 g |

Published limits for the 6000KV winding: 2S, 2-3 in props, 14 A peak, 120 W max, 120 mΩ, idle current 1.0 A at 7 V.
Source: [EMAX ECO Micro 1404 product page](https://shop.emaxmodel.com/products/emax-eco-micro-1404-2-4s-3700kv-6000kv-cw-brushless-motor-for-fpv-racing-rc-drone). I read the table from the page's Shopify product data (`.json`) because the HTML page rate-limited the fetch tool.

Checked, but with no 2S row:
- [EMAX E3 1404](https://shop.emax-usa.com/products/emax-e3-1404-brushless-motor): the 6000KV winding is rated 2-4S, 9.9 g with leads. Its only published row is 12 V on an HQ 3x1.6x3 prop (431 g, 19.26 A).
- [T-Motor F1404](https://store.tmotor.com/goods-1121-F1404.html): rated 3-4S, KV4600 is 9.34 g. Its tables are at about 16 V.
- [BETAFPV 1404 4500KV](https://betafpv.com/products/1404-4500kv-brushless-motors): rated 3-4S, 8.49 g. No thrust table.
- [Happymodel EX1404](https://www.happymodel.cn/index.php/2021/01/07/happymodel-ex1404-kv2750-kv3500-kv4800-brushless-motor/): 8.7 g. Its Gemfan 3018 tables are at 14.8 V only.

### Recomputed thrust and T/W for the current frame

Changes: per-motor thrust drops from 4.2 N to 2.40 N, and the motors go from 4 x 16 g (1507) to 4 x 8.6 g (ECO Micro 1404 6000KV). Everything else is unchanged from `check-report.md`.

| | Before (check-report) | With real 1404 @ 2S |
|---|---|---|
| Thrust per motor | 4.2 N (assumed) | 2.40 N (245 gf, 8 V, 100 %) |
| Total thrust | 16.8 N (1713 gf) | **9.61 N (980 gf)** |
| Motor mass | 64 g | 34.4 g |
| All-up weight | 369 g | **339.6 g** |
| T/W | 4.64 | **2.89** |

Notes:
- 2.89 is flyable for a GPS/autonomy platform, but not much margin for a 3-inch.
- `VehicleConfig.thrust_max_n = 4.2f` (`include/fc/config.hpp:26`) is 75 % higher than this motor can produce on 2S. The sim and mixer use it, so their hover throttle and saturation are optimistic. I did not change it.
- The frame's motor pattern (`#motor_bolt` = 12 mm, 1507 class) doesn't fit a 1404. These motors use a 9 x 9 mm M2 pattern.
- At full throttle, 4 x 10.9 A = 43.6 A. A 1000 mAh pack needs a real ≥45C rating, and the 20 A per-channel ESC is fine.
- The 8.6 g motor mass excludes the 100 mm, 28 AWG leads, which add roughly 0.5 g each (estimate).

## 2. Frame sized for a 30.5 x 30.5 mm stack (36 x 36 mm board), 3-inch props

Assumptions: same architecture as now (separate 4 mm CF arms under a 2 mm bottom plate, 2 mm top plate, 25 mm standoffs, prop hub at Z = 18 mm, same tray, mast and motor mounts), X layout. I targeted ≥ 25 mm prop-to-prop gap and ≥ 6 mm plan clearance to the top plate. The top plate is the one near the prop plane.

Layout choices:
- The M3 stack bolts at (±15.25, ±15.25) double as the frame standoffs. The FC sits on grommets instead of M2 nylon standoffs.
- Arm root sits at 28 mm radius, just clear of the stack holes at 21.6 mm radius. Arm bolts go at 32 and 40 mm radius, through the bottom plate only.
- The GPS mast moves inboard onto the smaller top plate, to about X = -15 mm. The NEO-M8N and its patch antenna move off the FC onto the mast as a module.

| Parameter | Current | 30.5 stack version |
|---|---|---|
| Wheelbase (diagonal motor-to-motor) | 254.6 mm | **150 mm** |
| `arm_length` (centre to motor axis) | 127.3 mm | **75 mm** (motor at ±53.0, ±53.0) |
| Adjacent motor spacing / prop-to-prop gap | 180.0 / 103.8 mm | 106.1 / **29.9 mm** |
| Top plate L x W | 140 x 108 mm, 14 mm chamfer | **56 x 56 mm**, 14 mm chamfer (reaches 29.7 mm along the diagonal) |
| Bottom plate L x W | 140 x 108 mm, 14 mm chamfer | **90 x 56 mm**, 12 mm chamfer (carries the 90 x 44 tray unchanged) |
| Prop-to-top-plate clearance | 11.4 plan / 14.55 3D | **7.2 mm plan / 11.5 mm 3D** (9 mm vertical) |
| Prop-to-bottom-plate clearance | 19.7 mm 3D | Overlaps the disc by 2.7 mm in plan, 16 mm below the prop plane |

The top plate sets the wheelbase. The arms could come in to about 140 mm wheelbase (about 23 mm prop gap, about 2 mm plan clearance to the top plate) before the top plate gets too close.

### Mass and T/W (same 1404 6000KV, 2S, 245 gf per motor)

The plate and arm masses are scaled from the Onshape volumes in `check-report.md` (CF 1.55 g/cm³). The electronics masses are estimates.

| Item | Current frame (g) | 30.5 stack frame (g) |
|---|---|---|
| Bottom plate | 45.3 | 14.7 |
| Top plate | 39.3 | 8.5 |
| Arms x 4 | 26.0 | 19.0 |
| Motor mounts, M3 standoffs, M2 standoffs/grommets | 7.7 | 7.7 |
| Battery tray + GPS mast | 28.9 | 28.9 |
| **Frame subtotal** | **147.2** | **78.9** |
| Flight controller | 40 (84 x 124 board) | 10 (36 x 36 board with the ESP32-S3 module, estimated) |
| GPS | 10 (patch only, NEO-M8N is on the board) | 12 (NEO-M8N + 25 mm patch module on the mast, estimated) |
| Motors (ECO Micro 1404 6000KV) | 34.4 | 34.4 |
| Props, ESC, 2S 1000 mAh LiPo | 78 | 78 |
| Hardware and wiring | 30 | 25 (shorter screws, fewer parts, estimated) |
| **All-up weight** | **339.6** | **238.3** |
| Total thrust | 980 gf (9.61 N) | 980 gf (9.61 N) |
| **T/W** | **2.89** | **4.11** |

Most of the 101 g saving comes from the plates (−61 g) and the FC board (−30 g). The 238 g result relies on the estimated FC, GPS and hardware masses. If they come in 15 g heavier, T/W drops to about 3.9.

Not done: no Onshape model of the smaller frame, no structural or vibration check of the shorter arms, no check of the 30.5 stack height against the 25 mm standoffs, and no in-flight thrust loss (bench thrust is static).
