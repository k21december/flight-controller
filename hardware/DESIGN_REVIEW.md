# Flight controller design review: Rev B (routed), with the Rev A → A.1 review kept below

## Rev B changes (schematic, outline, placement, routing)

Date: 2026-12-13. Rev A is kept in git (tag `rev-a`, commit 90093cd). Everything below "Rev A history" further down describes Rev A and is left as the record of that review.

Gate: `bash hardware/check_revb.sh` (from the repo root). It runs `check_revb_layout.sh` (ERC, board geometry, a negative self-test, DRC parity), `check_drc.sh` (fails on any DRC error, any unconnected item or any parity issue), checks that the F_Cu, B_Cu, Edge_Cuts Gerbers and PTH drill file are newer than the PCB, parses the Edge_Cuts Gerber to confirm the outline is at most 36 × 36 mm, checks this file states 0 ERC and 0 DRC errors, then runs `scripts/check.sh`.

### Rev B result

| Check | Tool | Errors | Warnings / other |
| --- | --- | --- | --- |
| ERC | `kicad-cli sch erc --severity-all` (`kicad/erc.rpt`) | **0** | 0 warnings |
| DRC | `kicad-cli pcb drc --schematic-parity --severity-all` (`kicad/drc.rpt`) | **0** | 0 warnings, 0 unconnected, 0 parity issues |
| Board | Edge_Cuts Gerber | — | 36.000 × 36.000 mm, 2 layers, 4 × M3 on 30.5 × 30.5 mm |

Copper: 574 track/via items, 50 vias (0.8/0.4 mm Power, 0.7/0.3 mm otherwise), about 1.07 m of track (908 mm at 0.2 mm, 139 mm at 0.3 mm, 24 mm at 0.5 mm), GND pour on both layers.

### What moved off-board, and why

| Removed | Why |
| --- | --- |
| U3 NEO-M8N, J3 U.FL, L2 (27 nH antenna bias), C8/C9/C10 and R11–R13 (GPS decoupling, straps, bias) | A NEO module (16 × 12 mm) plus U.FL and a 50 Ω line will not fit on 36 × 36 next to the ESP32 module. Off-board on the mast, the GPS antenna also sits away from the ESC, motor wires and the ESP32's own 2.4 GHz radio, which is where it receives best. And the board no longer carries an RF line, which was the main reason Rev A had an open stackup question. Rejected: a chip-antenna GPS on board (no room, and it would sit under the props' electrical noise). |

The GPS now arrives on **J3, a JST-GH 6-pin** (`Connector_JST:JST_GH_SM06B-GHS-TB_1x06-1MP_P1.25mm_Horizontal`) in Pixhawk GPS order: 1 +3V3, 2 GPS_TX (module TX → MCU RX, ESP32 IO18), 3 GPS_RX (MCU TX → module RX, IO17), 4 GPS_SCL (IO2), 5 GPS_SDA (IO1), 6 GND. Why GH: it latches, so a cable running up a vibrating mast can't walk out, and off-the-shelf M8N/M10 mast modules use this exact connector and pin order. Rejected: JST-SH (no latch), soldered wires (no way to swap the GPS). IO1 and IO2 were free, so SCL/SDA are wired with 4.7 k pull-ups (R11, R12) for the compass most mast GPS modules carry; no no-connect flags were needed. Firmware: `gps_tx`/`gps_rx` are unchanged (17/18); `gps_scl = 2` and `gps_sda = 1` were added to `BoardPins` in `include/fc/config.hpp`.

### Connector choices

| Connector | Choice | Why | Rejected |
| --- | --- | --- | --- |
| Motors | **J4, JST-SH 6-pin** (1.0 mm, side entry): 1 GND, 2 M1, 3 M2, 4 M3, 5 M4, 6 NC | Four 2.54 mm 3-pin headers need about 10 × 8 mm each, which the board doesn't have. Rev B assumes a 4-in-1 ESC on the 30.5 stack, so one cable carries all four signals plus a ground reference. **No +3V3 goes to the ESC**, which closes the Rev A open item (an ESC with its own BEC could back-feed +3V3). Pin 6 is left free for ESC telemetry later. | Solder pads (every stack teardown means desoldering, no polarisation). The 8-pin Betaflight-style harness with VBAT and current sense (the FC takes its power from J1 and doesn't measure current; and 4-in-1 ESC pinouts differ by vendor anyway, so a cable has to be made or checked either way). |
| Debug UART | **J5, JST-SH 4-pin**: 1 GND, 2 DBG_TX, 3 DBG_RX, 4 NC | Same family as J4, so one crimp tool and cable stock. It can stay plugged in while the board is on the stack. | Tag-Connect pads (needs a special cable and a clamp, and holes in an already crowded area). A 2.54 mm header (too big). |
| Battery | J1, JST-PH 2-pin vertical, kept from Rev A | Powers only the FC (< 1 A), the motors draw from the ESC's own XT connector. | Taking VBAT through the ESC harness (see above). |
| Buttons | SW1/SW2 changed from 6 mm THT to SMD PTS810 | The 6 mm THT switches were bigger than the space left. | — |
| USB-C | J2, kept, moved to the bottom side with its mouth at the bottom edge | Native USB on the ESP32-S3 is how firmware gets loaded and debugged. | — |

### Board outline and hole pattern

- Edge.Cuts is a 36.0 × 36.0 mm square, corner at (0, 0), centre at (18, 18). Rejected: rounded corners. The M3 hole centres are only 2.75 mm from each edge, and a corner radius would bite into the hole's courtyard for no gain.
- H1–H4 are 3.2 mm NPTH holes (`fc:MountingHole_3.2mm_M3_Stack30.5`, derived from `MountingHole_3.2mm_M3`) at (18 ± 15.25, 18 ± 15.25) mm, the standard 30.5 × 30.5 mm stack pattern, so off-the-shelf 4-in-1 ESCs and frames line up. The checker requires each within 0.05 mm.
- Each hole carries a copper keepout of radius 3.5 mm on both layers (tracks, vias, pours). The keepout allows pads, because KiCad otherwise flags the hole's own NPTH pad as `items_not_allowed`. Instead `check_revb_layout.py` fails if any other footprint's copper pad comes within 3.5 mm of a hole centre. The keepout reaches past the board edge; that is harmless.
- NPTH rather than plated: the stack screws don't need to be grounded, and an unplated hole can't short a pour to a metal standoff.

### Placement (`hardware/place_revb.py`, scripted so it can be re-run)

- **ESP32-S3-WROOM-1 (U1)** on top, antenna at the top edge. A rule-area keepout (no copper, no footprints) covers the antenna on both layers, x 6–30 mm, y 0–6.5 mm. Espressif's guideline is to put the antenna over the board edge or leave about 15 mm of clear board on each side; a 36 mm board can't, so the keepout is clipped to ±12 mm around the module centre (`fc:ESP32-S3-WROOM-1_EdgeAntenna`). **Open item:** H1 and H2 sit beside the antenna, and metal M3 standoffs there will detune it somewhat. Nylon standoffs would avoid that. The firmware does not use Wi-Fi or Bluetooth yet, so nothing flight-critical depends on the antenna today.
- **IMU (U2)** on the bottom at (18, 19.8), 1.8 mm from the board centre, so rotation about the centre puts almost no centripetal acceleration on it. Its 100 nF and 10 µF caps sit right beside it. **Open item:** it sits under the ESP32 module, whose heat can add gyro bias drift with temperature; the EKF's bias states absorb slow drift.
- **Buck (U4, L1, C1, C2)** on the bottom right, input cap, IC, inductor and output cap within about 8 mm, to keep the switching loop small. Feedback divider R5/R6 next to it.
- **Connectors** at the edges with their mouths facing out: GPS (J3) and debug (J5) on the left, ESC (J4) on the right, USB-C (J2) at the bottom edge on the bottom side, battery (J1) on the right above H4.
- Bottom-side passives are used. The board is SMD on both sides plus one THT connector (J1).

### Layer count: 2 (confirmed by routing)

Freerouting completed every connection on 2 layers, and KiCad DRC agrees, so the board stays 2-layer. The only reason Rev A had to think about 4 layers was the GPS 50 Ω RF line, now off-board. 4 layers would give a solid ground plane under the ESP32 and IMU, but costs noticeably more per prototype run and takes longer at budget fabs; the GND pours on both sides (below) get part of that benefit. Rejected: 4 layers "just in case", because nothing failed on 2.

### Net classes (set before routing, in `kicad/flight-controller.kicad_pro`)

| Class | Nets | Track / clearance |
| --- | --- | --- |
| Power | VBAT, VBUS, VIN_BUCK, SW | 0.5 / 0.2 mm |
| Supply | +3V3, GND | 0.3 / 0.2 mm |
| Default | everything else | 0.2 / 0.2 mm |

### Routing (phase 2)

**Method.** `python3 hardware/autoroute.py --passes 200` (pcbnew → Specctra DSN → Freerouting 2.6.0 headless → SES → pcbnew, then zone refill). Freerouting completed all 99 nets at **pass 24** (0 unrouted, 0 violations by its own check), then ran 3 optimizer passes. About 4 CPU-minutes. Rejected: hand-routing (slow and error-prone at the IMU's 0.5 mm pitch; an earlier tool-call-by-tool-call attempt burned money without finishing), and KiCad's interactive router (no headless autoroute, so not repeatable).

**Router settings, and why each one.** The DSN carries net-class widths and clearances but not everything KiCad checks, so `autoroute.py` passes these explicitly. The first run had none of them; the right-hand column is what that run produced in KiCad DRC.

| Setting | Why | What happened without it |
| --- | --- | --- |
| `router.copper_to_edge_clearance_um=310` | KiCad's board rule is 0.3 mm copper-to-edge; the DSN doesn't carry it. 10 µm margin for rounding. | 3 `copper_edge_clearance` errors (0.2675 mm). |
| `router.automatic_neckdown=false`, `router.neck_width_um=200` | Freerouting's fallback necks tracks to 0.15 mm when it gets stuck, below the board's 0.2 mm minimum (and below what I want to ask a budget fab for). Pinning the neck to 200 µm means any neck still passes DRC. | 129 `track_width` errors (0.15 mm). |
| `router.autorouter.stagnation_pass_limit=30` | The default gave up after ~10 passes without improvement, with 1 connection left. | Stopped at pass 18 with 1 unrouted. |

Tried and rejected: **no neck-down at all.** With the 0.3 mm GND class and 0.5 mm Power class enforced everywhere, Freerouting left 15 connections open, mostly IMU (U2) GND pads, because 0.3 mm of track can't get between 0.28 mm pads on a 0.5 mm pitch. Necking to 0.2 mm near fine-pitch pads is normal practice.

**Consequence: some Power-class copper is 0.2 mm, not 0.5 mm.** The router started some power connections at the neck width. Measured after routing:

| Net | At 0.5 mm | At 0.2 mm | Worst-case current | 0.2 mm, 1 oz outer, +10 °C (IPC-2221) |
| --- | --- | --- | --- | --- |
| VIN_BUCK | 0 | 53.7 mm | ≈ 0.43 A (3.3 V × 0.5 A ESP32 TX peak ÷ 85 % ÷ 4.55 V on USB after the diode) | ≈ 0.74 A |
| VBUS | 13.2 mm | 14.9 mm | ≤ 0.5 A (USB 2.0 port) | ≈ 0.74 A |
| SW | 4.5 mm | 1.3 mm | ≈ 0.6 A (load + ripple) | short neck at the IC pin |
| VBAT | 6.7 mm | 0 | — | — |

So 0.2 mm carries the real current with margin, and KiCad DRC (which enforces the 0.2 mm board minimum, not the class width) is satisfied. I left it rather than scripting a widening pass. The interview answer: "the class width is the router's target, the minimum is the DRC rule; I checked the actual current against IPC-2221 for every power net that came out narrower." **Open:** a human may widen VIN_BUCK by hand in KiCad where there is room; it's cosmetic for current, but lowers the buck's input impedance.

**DRC fixes after routing** (`hardware/post_route_fixes.py`, run as `python3 hardware/post_route_fixes.py <drc.json>`; it refuses to run unless the board has exactly this routing: 574 track/via items, 50 vias):

| Found by KiCad DRC | Cause | Fix | Rejected |
| --- | --- | --- | --- |
| No GND pour (not a DRC error, a review finding) | Rev A had GND pours on both sides; the Rev B placement board lost them, so every ground return ran through 0.2–0.3 mm tracks. | Add a GND zone on F.Cu and B.Cu over the whole outline (0.2 mm clearance, 0.2 mm min width). The antenna and M3-hole rule areas keep them out of those areas. | Re-routing from scratch with the pours in place (the router would treat GND as planes and use fewer GND tracks). It would also work; it changes a DRC-clean routing for no electrical gain, since every GND pad is already tied by track. A future `autoroute.py` run will export the pours as planes automatically. |
| 3 × `starved_thermal` (J1 pad 2, J2 shell S1 on B.Cu) after adding the pours with thermal reliefs | On THT pads near tracks the spokes landed in small pour islands; the rule wants 2 spokes to the main pour. | **Solid** pad connection for the whole pour. | Lowering the minimum spoke count (hides the problem). Per-pad overrides (more special cases to explain). Solid joints are harder to hand-solder on a big board; on 36 × 36 mm with 1 oz copper there is little copper to sink heat. Tombstoning risk on small passives: flagged for the assembler below. |
| 35 silkscreen warnings (`silk_overlap`, `silk_over_copper`) carried over from placement | Reference designators on pads or on each other. A fab clips silk off pads, so they'd print broken. | Move each flagged reference to the first clear spot around its part (0/90°, 1.0 then 0.8 mm text; 0.8 mm is the board's min text height). 11 moved. 12 had no clear spot and are hidden on silk: C7, C11, D3, J1, J2, J5, R3, R4, R10, SW1, SW2, U2. They stay on the fab layer and in the pick-and-place file. | Shrinking text below 0.8 mm (fabs blur it). Leaving the warnings (they don't fail DRC, but they print badly). |

After these: **0 errors, 0 warnings, 0 unconnected, 0 parity issues.** No DRC rule was loosened at any step.

### Outputs (regenerate with `bash hardware/export_fab.sh`)

- `out/flight-controller-{F_Cu.gtl, B_Cu.gbl, F_Mask.gts, B_Mask.gbs, F_Paste.gtp, B_Paste.gbp, F_Silkscreen.gto, B_Silkscreen.gbo, Edge_Cuts.gm1}`: Gerbers (`--subtract-soldermask`), plus `-job.gbrjob`.
- `out/flight-controller-PTH.drl`, `-NPTH.drl`: Excellon drill, plated and unplated separate (the M3 holes are NPTH). `-PTH-drl_map.gbr`, `-NPTH-drl_map.gbr`: drill maps.
- `out/flight-controller-pos.csv`: pick-and-place, both sides, mm.
- `out/bom.csv`: grouped BOM (MPNs still tagged `VERIFY`; mounting holes excluded because they are drilled, not bought).
- `kicad/renders/pcb-top.png`, `pcb-bottom.png` (3D render of the routed board), `schematic.pdf`.
- The script deletes the old `out/` files first, so no Rev A file can sit beside Rev B ones. Rev A outputs are in git at tag `rev-a`.

### What a human must verify before any order (nothing has been ordered or quoted)

1. **MPNs:** every BOM line is tagged `VERIFY`. Check each part number, package and rating against its datasheet (TPS62160 input range, SS14 current, the 0805 caps' voltage rating and DC-bias derating at 8.4 V).
2. **IMU land pattern:** the ICM-42688-P LGA footprint, pin 1 and the pads against TDK DS-000347. The GND pads between signal pads are now reached by necked 0.2 mm tracks; confirm in the 3D viewer.
3. **Antenna keepout:** the ESP32 antenna keepout is clipped to ±12 mm (Espressif asks for more). H1/H2 metal standoffs sit beside it; use nylon or accept some detuning. Check the pours stop at the keepout in KiCad's 3D view.
4. **JST-GH GPS pinout:** J3 is +3V3, GPS_TX, GPS_RX, SCL, SDA, GND (Pixhawk order). Check it against the actual mast GPS module's datasheet and cable; some modules swap TX/RX naming or need 5 V. Do the same for the 4-in-1 ESC on J4.
5. **Fab capabilities:** 0.2 mm track / 0.2 mm space, 0.3 mm min drill, 0.7 mm min via, 0.3 mm copper-to-edge, 2 layers, 1 oz, 36 × 36 mm. These are inside typical budget-fab limits, but confirm against the chosen fab's current rules (not checked here; no quote requested).
6. **Solid pad connections:** all GND pads join the pour solid. Tell the assembler; for reflow of 0402/0603 parts this is common, but hand rework needs more heat.
7. **Necked power tracks:** VIN_BUCK runs at 0.2 mm (see the table above). Widen by hand if desired.
8. **Still open from Rev A/phase 1:** ESP32 bulk cap to 22 µF, USB ESD protection and a VBUS fuse, ESC accepts 3.3 V PWM.

---

# Rev A history

## Flight controller design review, revision A → A.1 (schematic)

Date: 2026-12-11. Tools: KiCad 9.0.2 `kicad-cli` and the `kicad-sch` MCP tools. Nothing was ordered, flashed or bought.

Evidence for every check below is the netlist (`kicad/flight-controller.net`, exported after the fixes). In it, `U1.11` means U1 pin 11.

**About the datasheet values:** web access was blocked during this review, so no datasheet was opened. Electrical limits marked *(mem)* come from memory, and limits marked *(lib)* come from the description in KiCad's stock symbol library. All of them, and every MPN in the BOM (each tagged `VERIFY`), need a person to check them against the PDF before any order.

## ERC

| Run | Errors | Warnings |
| --- | --- | --- |
| Before review (`run_erc` with project path, and `kicad-cli sch erc --severity-all`) | 0 | 0 |
| Mid-review, after the regulator swap | 0 | 5 (`same_local_global_label`: the new U4/U3/C11 stubs had local labels where the sheet uses global labels) |
| Final (`kicad/erc.rpt`) | **0** | **0** |

The warnings were fixed by turning those labels into global labels. No warning is left to justify. ERC passing told us nothing about the regulator voltage, which is why this review exists.

`bash hardware/check_erc.sh` runs ERC with `--severity-error --exit-code-violations` and exits non-zero on any error.

## Schematic checks

### Power

| Check | Result | Evidence |
| --- | --- | --- |
| TLV62569 input rating vs 2S pack | **FAIL (fixed)** | The TLV62569 is rated for 2.5–5.5 V input with an absolute maximum of 6 V *(mem)*. The KiCad symbol only says "Output 0.6V-5.5V" *(lib)*. The 2S pack reaches 8.4 V, minus one SS14 drop (about 0.45 V), so roughly 7.9 V would reach VIN. That's above the absolute maximum even if my 6 V figure is a little off, so the part would be damaged on the first charged pack. The schematic was also using the *TLV62568* (1 A) symbol with a "TLV62569" value. |
| Replacement regulator | **TPS62160DGK** | TI 1 A synchronous step-down converter, **3–17 V input** *(lib)*, VSSOP-8 (`Package_SO:MSOP-8_3x3mm_P0.65mm`, both from KiCad stock libraries). See "Why the TPS62160" below. |
| Feedback divider | PASS | Vref is 0.8 V *(mem)*. With R5 = 316 k (top) and R6 = 100 k (bottom), Vout = 0.8 × (1 + 316/100) = **3.33 V**. The divider draws 8 µA. The old 453 k/100 k was sized for the TLV's 0.6 V reference and would give 4.42 V on this part. |
| VOS / PG / EN | PASS | `U4.6 VOS` on +3V3 (the output sense pin must see Vout). `U4.3 EN` on VIN_BUCK (always on). `U4.8 PG` has a no-connect flag, since PG is open-drain and nothing uses it. `U4.1 PGND` and `U4.4 AGND` are on GND. |
| Inductor L1 | PASS *(verify Isat)* | 2.2 µH is the value the TPS62160 datasheet uses for 3.3 V out *(mem)*. Ripple at 7.9 V in and about 2.5 MHz: ΔI = 3.3·(1 − 3.3/7.9)/(2.2 µH·2.5 MHz) ≈ 0.35 A, which gives a peak of about 1.2 A at 1 A load. The MAPI-4020 part's saturation current must be ≥ 1.5 A. |
| Input cap C1 | PASS | 10 µF X5R 0805, and the MPN is a **25 V** part, so DC-bias derating at 8 V still leaves several µF. |
| Output cap C2 | PASS (marginal) | 22 µF 0805. At 3.3 V bias the effective value is about 10 µF, but C4 (10 µF), C7 (10 µF) and C9 (10 µF) sit on the same rail. |
| Diode-OR D1/D2 | PASS | `D1.2 A`=VBAT, `D2.2 A`=VBUS, both cathodes on VIN_BUCK. With only USB connected, VIN ≈ 4.5 V. That still regulates because the TPS62160 goes to 100% duty near dropout *(mem)*. D1 also gives reverse-polarity protection on J1. |
| Load budget | PASS | ESP32-S3 Wi-Fi TX peak of about 0.5 A, plus GPS about 30 mA, plus IMU < 1 mA, against a 1 A regulator. |

**Why the TPS62160 (decided here, but a human should confirm, see below):** it is the smallest change that fixes the error. It's a synchronous buck like the TLV, so efficiency stays high, and its 3–17 V range covers 2S with margin (and 3S/4S if the pack changes). It runs at 100% duty, so the USB-only path at about 4.5 V still gives 3.3 V. It has a leaded VSSOP-8 package with no exposed pad, so it can be hand-soldered and inspected. The symbol and footprint are in KiCad's stock libraries. The rejected options:
- **AP63203WU** (fixed 3.3 V, 3.8–32 V, 2 A, TSOT-23-6, also in the stock library): it needs no divider and has more current, but its 3.8 V minimum input is close to the USB path after the diode, and its frequency is lower, so the inductor is bigger.
- **TPS62130** (3–17 V, 3 A): 3 A isn't needed, and its QFN-16 is harder to hand-assemble.

### ESP32-S3-WROOM-1 (U1)

| Check | Result | Evidence |
| --- | --- | --- |
| EN RC delay | PASS | Net EN: `R7` 10 k to +3V3, `C3` 1 µF to GND, `SW1` to GND, `U1.3`. τ = 10 ms, which matches Espressif's 10 k / 1 µF recommendation *(mem)*. |
| GPIO0 boot button | PASS | Net IO0: `R8` 10 k to +3V3, `SW2` to GND, `U1.27`. |
| Strapping GPIO3/45/46 not driven | PASS | `U1.15 IO3`, `U1.26 IO45` and `U1.16 IO46` each carry a no-connect flag and appear on no net. The module's internal straps decide the boot mode. |
| 3V3 decoupling | PASS (see human item 2) | `C4` 10 µF and `C5` 100 nF on +3V3 next to `U1.2`. |
| USB D−/D+ on GPIO19/20 | PASS | `U1.13 USB_D-` ← R4 22 Ω ← J2 A7/B7. `U1.14 USB_D+` ← R3 22 Ω ← J2 A6/B6. |
| Unused GPIO | PASS | IO1, 2, 15, 16, 21, 35–42 and 47, 48 all carry no-connect flags. IO35–37 are used by the octal PSRAM on the N8R8/N16R8 module variants, so leaving them unconnected is correct whichever variant is fitted. |

### ICM-42688-P (U2)

| Check | Result | Evidence |
| --- | --- | --- |
| SPI pins match the GPIO map | PASS | SCK `U2.13`–`U1.20 IO12`, MOSI `U2.14 SDI`–`U1.19 IO11`, MISO `U2.1 SDO`–`U1.21 IO13`, CS `U2.12`–`U1.18 IO10`, INT1 `U2.4`–`U1.17 IO9`. |
| CS pull-up | PASS | `R10` 10 k from IMU_CS to +3V3 keeps the IMU from latching I²C mode while the ESP32 boots. |
| VDD/VDDIO decoupling | **FAIL (fixed)** | The datasheet asks for a 100 nF on each of VDD (pin 8) and VDDIO (pin 5) *(mem)*. There was only one 100 nF (C6) plus a 10 µF (C7). Added **C11 100 nF**, so each supply pin has its own cap. Both pins are on +3V3, so on the PCB each cap has to sit at its own pin. |
| Unused pins | PASS (verify) | RESV pins 2, 3, 7, 10, 11 and INT2/FSYNC (pin 9) are all tied to GND. Grounding the RESV pins and FSYNC follows common practice. INT2 defaults to open-drain, active low *(mem)*, so grounding it is safe **as long as the firmware never sets INT2 to push-pull**. `src/icm42688.cpp:15` writes INT_CONFIG = 0x03, which leaves the INT2 bits (3 and 4) at 0, so INT2 stays open-drain. |

### NEO-M8N (U3)

| Check | Result | Evidence |
| --- | --- | --- |
| UART cross-over | PASS | Module TXD `U3.20` → net GPS_TX → `U1.11 IO18` (the MCU's RX). Module RXD `U3.21` ← net GPS_RX ← `U1.10 IO17` (the MCU's TX). TIMEPULSE `U3.3` → `U1.22 IO14`. |
| D_SEL / RESET_N / SAFEBOOT_N | PASS | 10 k pull-ups R11, R12 and R13. D_SEL high selects UART + DDC. |
| VDD_USB | **FAIL (fixed)** | `U3.7 VDD_USB` was on +3V3 while USB_DM/DP (`U3.5/6`) are unconnected. u-blox says to connect VDD_USB to GND when USB isn't used *(mem, NEO-M8 hardware integration manual)*. Moved it to GND. |
| V_BCKP | PASS (design choice) | `U3.22 V_BCKP` is tied to VCC (+3V3), which is the documented connection when there's no backup battery. Consequence: every power-up is a cold start (about 26 s TTFF). See human item 6. |
| RF bias to U.FL | PASS (see human item 5) | VCC_RF `U3.9` → `L2` 27 nH → GPS_RF (`U3.11 RF_IN`, `J3.1`). `C10` 10 nF decouples VCC_RF to GND. RF_IN is DC-blocked inside the module *(mem)*, so injecting the bias at the pin is the u-blox reference topology. LNA_EN (`U3.14`), EXTINT, SDA, SCL and USB_DM/DP carry no-connect flags. |

### USB-C (J2)

| Check | Result | Evidence |
| --- | --- | --- |
| 5.1 k on CC1 and CC2 separately | PASS | `J2.A5`–`R1` 5.1 k–GND and `J2.B5`–`R2` 5.1 k–GND, on separate nets USB_CC1 and USB_CC2. |
| VBUS protection | PASS (minimal) | Only D2 (reverse blocking). There's no ESD array and no fuse. See human item 3. |
| Shield | PASS (choice) | `J2.S1` is tied directly to GND. See human item 3. |
| SBU1/SBU2 | PASS | Each has a no-connect flag. |

### Headers

| Check | Result | Evidence |
| --- | --- | --- |
| J4–J7 motor headers | PASS (see human item 4) | Pin 1 GND, pin 2 +3V3, pin 3 = M1–M4 on `U1.4–7` = IO4–IO7, matching the GPIO map. |
| J8 debug header | PASS | 1 GND, 2 +3V3, 3 `U1.37 TXD0` (GPIO43), 4 `U1.36 RXD0` (GPIO44). |
| Status LED | PASS | IO8 `U1.12` → R9 1 k → D3 → GND. |
| No unintentional unconnected pins | PASS | ERC reports no `pin_not_connected`. Every unused pin has a no-connect flag (listed above) or is a no-connect pin type in the symbol (NEO RESERVED 15–17). |

## Changes made

1. **U4: TLV62569DBV → TPS62160DGK**, footprint SOT-23-5 → `Package_SO:MSOP-8_3x3mm_P0.65mm`. VIN and EN go to VIN_BUCK, VOS to +3V3, PGND and AGND to GND, and PG gets a no-connect flag.
2. **R5: 453 k → 316 k**, setting Vout to 3.33 V for the 0.8 V reference.
3. **U3 VDD_USB moved from +3V3 to GND** (USB not used).
4. **Added C11 100 nF**, so the IMU's VDD and VDDIO each have their own 100 nF.
5. Changed the sheet note from "TLV62569" to "TPS62160 (3-17 V in)".
6. Added an **MPN** property to all 43 parts (all tagged `VERIFY`).
7. Added outputs: `out/bom.csv`, `kicad/flight-controller.net` and `kicad/renders/schematic.pdf`, plus `check_erc.sh`.
8. Added a do-not-re-run warning to `tools/build_hardware.py` and `tools/build_pcb.py`. They generated revision A, and running either again would overwrite these edits. (Phase 5 removed both generators and `pcb_plan.py`; they remain in git history before the commit that removed them.)

The PCB was **not** touched. U4's footprint changed and C11 is new, so phase 4 has to import the netlist and re-place the buck area.

## Needs a human decision

1. **The regulator choice itself.** TPS62160DGK is my proposal. The alternatives are the AP63203WU (fixed 3.3 V, 2 A) or making the board 1S/USB-only and keeping a 5.5 V part. Before ordering, confirm in TI's datasheet the VIN range, the 0.8 V reference, the 2.2 µH / 22 µF recommendation, and the maximum divider resistance.
2. **ESP32 bulk capacitance.** C4 is 10 µF. As I remember it, Espressif's module reference circuit shows 22 µF + 100 nF at 3V3. Changing C4 to 22 µF costs nothing and gives more margin for Wi-Fi TX bursts.
3. **USB protection.** There's no ESD diode array (USBLC6-2SC6 is the usual one) and no VBUS polyfuse. The shield is tied straight to GND (the alternative is 1 MΩ ∥ 4.7 nF). These are fine on a bench but worth adding for a field device.
4. **+3V3 on motor header pin 2.** Many ESCs put 5 V from their own BEC on the middle pin of the signal lead. That would back-feed this board's 3.3 V rail through the header and could damage the ESP32, IMU and GPS. The options are to leave pin 2 unconnected, fit a solder jumper, or confirm the ESCs don't drive it. **I recommend leaving it unconnected.**
5. **Active-antenna supply.** There's no current-limit resistor or short protection between VCC_RF and the antenna. As I recall, u-blox's reference adds a 10 Ω series resistor. It matters if the antenna cable can short. Also confirm that the chosen antenna is active (an LNA powered at 3.3 V). For a passive antenna, remove L2 and C10.
6. **GPS backup supply.** V_BCKP is tied to VCC, so there's no hot start. A small coin cell or supercap on V_BCKP would cut TTFF from about 26 s to about 1 s after short power cycles.
7. **ICM-42688-P unused pins.** Check the RESV and pin 9 handling against the DS-000347 pin table. Check the pin-1 orientation of the LGA footprint (Figure 16).
8. **MPNs.** All 43 are tagged `VERIFY`. Pay special attention to: the ESP32 flash/PSRAM variant (N8 vs N8R8), L1's saturation current (needs ≥ 1.5 A), and L2. u-blox's reference uses an 0402 LQG15 part, and this board uses an 0805 footprint.
9. **TPS62160 PG pin.** It's left unconnected. Routing it to a spare GPIO would let the firmware see brown-outs. That's optional.
10. **BOM grouping.** J4–J7 show up as separate rows because their Values (M1–M4) differ, and the grouping is by Value + Footprint. They're the same part.

## PCB

Phase 4 placed the board and Phase 6 (2026-12-12) routed it. **Status: routed. DRC: 0 errors, 0 unconnected, 2 warnings (explained below). Gerbers and drill files are in `out/`.**

### DRC counts

| | Old report (rev A) | Phase-4 start | Phase-4 end (placed) | After autoroute | **Now** |
|---|---|---|---|---|---|
| Errors (excluding unconnected) | 56 | 51 | 5 | 7 | **0** |
| Warnings | 149 | 68 | 10 | 12 | **2** |
| Unconnected pads | 74 | 101 | 78 | 4 | **0** |

Schematic parity (`kicad-cli pcb drc --schematic-parity`) also reports 0 issues. The phase-4 start errors (18 hole clearance, 16 clearance, 16 solder-mask bridge, 1 items-not-allowed) all came from a stale B.Cu GND fill. Refilling cleared them, with no rules relaxed.

### Phase 4 changes (placement)

1. **`update_pcb_from_schematic`** against the A.1 schematic. 157 pads bound, no net changes left over.
2. **Mounting holes restored** at (6,8), (78,8), (6,100), (78,96) as H1–H4 after `delete_stale` removed them.
3. **Removed 19 leftover track segments** from the old routing. The 61 GND stitching vias stay. With a pour on both sides they tie the two ground planes together.
4. **Refilled the B.Cu GND zone** (the cause of all 51 starting errors) and **added a GND pour on F.Cu**.
5. **Antenna keepout.** The two keepout rule areas over the ESP32-S3 antenna (x 12–64, y 0.2–29.2) are unchanged. They go into the DSN as keepouts, so the router respects them too. DRC reports no items-not-allowed.

### Net classes (in `kicad/flight-controller.kicad_pro`)

| Class | Nets | Track | Clearance | Via |
|---|---|---|---|---|
| Power | VBAT, VBUS, VIN_BUCK, SW | 0.5 mm | 0.2 mm | 0.8 / 0.4 mm |
| Supply | +3V3, GND | 0.3 mm | 0.2 mm | 0.7 / 0.3 mm |
| Default | all signals | 0.2 mm | 0.2 mm | 0.7 / 0.3 mm |

**Why two power classes.** The Power nets carry battery or USB current into the buck: up to about 1 A at the input, more at a stall. 0.5 mm of 1 oz outer copper carries roughly 1.2–1.5 A at a 10 °C rise (IPC-2221 estimate). Phase 4 had also put +3V3 and GND in that 0.5 mm class. Both nets land on U2's 0.28 mm pads at a 0.5 mm pitch, where a 0.5 mm track can't enter without breaking clearance to the next pad. So they got their own 0.3 mm class. 0.3 mm still carries about 1 A, twice the ESP32's ~0.5 A Wi-Fi TX peak, and it fits the IMU land. GND current flows mostly through the two pours anyway; its tracks are short pad-to-pour stubs. Signals stay at 0.2 mm track and 0.2 mm space (8 mil), well above the usual budget-fab minimum of 0.127 mm.

### Routing (Phase 6): how it was done

`hardware/autoroute.py` runs the whole flow headless:

1. `pcbnew.LoadBoard`, then `pcbnew.ExportSpecctraDSN`. The DSN carries the net-class widths (500/300/200 µm) and exports the two GND pours as `plane`s. Freerouting therefore treats GND as already connected through the planes and only fans out vias to them.
2. Freerouting 2.6.0 (`java -jar freerouting-2.6.0.jar -de fc.dsn -do fc.ses -mp 100 --gui.enabled=false`). It needs Java 25; Java 21 fails with `UnsupportedClassVersionError` (class file 69). It finished in about 12 s: 75 nets routed, 0 unrouted, 0 violations by its own check, 1294 mm of track, 88 vias (61 of them the existing GND stitching vias).
3. `pcbnew.ImportSpecctraSES`, refill all zones, `pcbnew.SaveBoard`.

Freerouting's own "0 violations" did not mean KiCad agreed. KiCad DRC afterwards found **7 errors, 12 warnings and 4 unconnected pads**. `hardware/post_route_fixes.py` fixes those, again through the pcbnew API:

| Problem after autoroute | Cause | Fix |
|---|---|---|
| 4 unconnected: U2 GND pads 2/3/6/7 | Freerouting assumed the GND plane would reach every GND pad. On the 0.5 mm-pitch LGA the pour can't get between the pads (0.22 mm gap minus 0.2 mm clearance). | A 0.25 mm F.Cu strap under U2 on the midline between the pad rows. It ties pads 2, 3, 6, 7 to pads 9–11, which do reach the pour and a stitching via. The strap is about 0.47 mm from every non-GND pad. |
| 2 × `track_width` 0.15 mm, then 0.189 mm clearance on IMU_SCK | Freerouting necked IMU_SCK down to squeeze between U2 pad 14 and an IMU_MISO via. | Moved the MISO via 0.48 mm onto MISO's own track corner, then rerouted the SCK jog as a 45° that starts earlier, at y = 55.4. Clearance is now ≥ 0.2 mm everywhere. |
| 5 × `starved_thermal` (U2 pad 9, U4 pads 1 and 4, C5 pad 2, C10 pad 2) | The F.Cu pour's 0.5 mm spokes leave room for only one spoke on these small pads, and the rule wants 2. | U2 pad 9 is now fed by the strap as well. U4/C5/C10 GND pads use a **solid** zone connection (per-pad override), which lowers ground impedance for the buck and the decoupling caps. The spoke-count rule was not lowered. |
| 10 silkscreen warnings (6 overlap, 4 over copper) | Reference designators sitting on pads or on other silk. | Moved the L2, R4, R6, R11, D2, C8 and R7 references to the first spot around each footprint that is clear of pads, silk and the board edge. |

`post_route_fixes.py` is tied to this exact routing. It checks for the via and track segments it expects and refuses to run otherwise. Freerouting can produce a different result on another run, so after a re-route you redo these by hand.

### Remaining warnings (2)

| Type | Item | Why it is left |
|---|---|---|
| lib_footprint_mismatch | U1 `RF_Module:ESP32-S3-WROOM-1` | The module's built-in antenna keepout is defined on `*.Cu` in the library. When pcbnew saves a 2-layer board it writes that as `F.Cu B.Cu`, so the footprint no longer matches the library byte for byte. Pads and geometry are identical. "Update footprint from library" would bring the warning back on the next save. |
| lib_footprint_mismatch | J3 `Connector_Coaxial:U.FL_Hirose_U.FL-R-SMT-1_Vertical` | Same cause: the footprint's keepout layer set. |

### Things a human should look at in the routing

- **GPS_RF** (J3 → L2/C10 → U3 RF_IN) is 6.3 mm of 0.2 mm track with no vias. That's short and direct, but it isn't a designed 50 Ω line. On 1.6 mm FR-4, 50 Ω coplanar waveguide over ground needs a track of roughly 1 mm or more, with a defined gap. Set the stackup, then hand-route it at the right width.
- **USB.** The connector-side USB_DP/DM run 7.7 / 6.9 mm and the MCU-side USB_DP_MCU/DM_MCU run 66.0 / 67.3 mm, with no vias. They're routed as two single-ended nets, not a 90 Ω pair, and have 1.3 mm of skew on the long section. At USB full speed (12 Mbit/s, the ESP32-S3's PHY) that skew is harmless (well under 1 % of a bit time), but a hand-routed coupled pair would be cleaner.
- **Buck hot loop.** VIN_BUCK (11.7 mm) and SW (2.9 mm) have no vias and stay on F.Cu. Check in the layout that C1's GND return to U4 PGND is short. Moving C1 about 1.5 mm closer to U4 would still help.
- **Autorouted look.** 1294 mm of track on an 84 × 124 mm board, and +3V3 alone is 298 mm. That is long; Freerouting takes long detours around the antenna keepout and the modules. It's electrically fine at these currents, but a person tidying the routing in KiCad would shorten it.

### Placement checks

- **IMU vs buck:** U2 (36, 57.6) is about 58 mm from L1 (74.2, 101). The ESP32 module and the GPS sit between them.
- **Courtyards:** DRC reports no courtyard overlaps and no co-located holes.

### Outputs

All under `hardware/`:

- `out/flight-controller-{F_Cu.gtl, B_Cu.gbl, F_Mask.gts, B_Mask.gbs, F_Paste.gtp, B_Paste.gbp, F_Silkscreen.gto, B_Silkscreen.gbo, Edge_Cuts.gm1}`: Gerbers (`kicad-cli pcb export gerbers --subtract-soldermask`).
- `out/flight-controller-job.gbrjob`: Gerber job file.
- `out/flight-controller-PTH.drl`, `out/flight-controller-NPTH.drl`: Excellon drill files in mm, plated and non-plated holes kept separate (NPTH: the 2.2 mm M2 mounting holes and the 0.65 mm USB-C locating pegs). `*-drl_map.gbr` are the drill maps.
- `out/flight-controller-pos.csv`: pick-and-place (unchanged, since no footprint moved). `out/bom.csv`: BOM.
- `kicad/renders/pcb-top.svg`, `pcb-bottom.svg`: routed board.
- `kicad/drc.rpt`: the current full DRC report.

These are review artifacts. **Nothing has been ordered.**

### Needs a human decision (PCB)

1. **Fab choice.** The rules used are 0.2 mm track and space, 0.3 mm minimum drill, 0.7 mm via diameter, 0.3 mm copper-to-edge, 1.6 mm FR-4 and 1 oz copper. Confirm the chosen fab's 2-layer capabilities are at or below these numbers (typical budget fabs: 0.127 mm track and space, 0.2–0.3 mm drill), and decide whether GPS_RF needs a controlled-impedance stackup.
2. **IMU land and pin 1.** Check the `fc:ICM-42688-P_LGA-14` pad sizes, the 0.5 mm pitch, the pin-1 corner and the pin-9/RESV handling against TDK DS-000347 (package drawing and pin table) The fan-out is routed now, so a pad change means re-routing U2.
3. **GNSS antenna and RF match.** U.FL J3 → L2/C10 bias network → NEO-M8N RF_IN. Decide between an active and a passive antenna, the series current limit (u-blox reference: 10 Ω), and the 50 Ω trace geometry for the actual stackup. The current trace is a 0.2 mm autorouted track, not a designed 50 Ω line.
4. **ESC signal level.** M1–M4 are 3.3 V PWM straight from the ESP32. Confirm the ESCs accept a 3.3 V logic high. Most BLHeli/DShot ESCs do, but some older PWM ESCs want 5 V and would need a level shifter. Also see item 4 above (+3V3 on header pin 2).
5. **Mounting holes and frame fit.** The four M2 holes at (6,8), (78,8), (6,100), (78,96) aren't on a symmetric pattern, and the bottom two differ by 4 mm. Confirm the hole pattern against the target frame (common stacks are 30.5×30.5 mm or 20×20 mm, which this 84×124 mm board doesn't fit). Moving a hole now means re-routing the copper around it.
6. **Assembly.** U2 is a 14-pin LGA with no visible leads, so it needs stencil and reflow, plus X-ray or a functional test after. It can't be hand-soldered with an iron. The ESP32 module's GND pad also needs reflow or hot air. Decide between fab assembly and in-house assembly.
7. **Solid GND connections on U4 pads 1/4, C5 and C10.** These replace thermal reliefs to clear `starved_thermal`. Solid is better electrically, but a small 0603 pad tied to a large pour can tombstone during reflow. Accept it, or move the caps so two spokes fit.
8. **Autorouted board.** Decide whether to accept the autorouted copper or hand-tidy it in KiCad first, especially GPS_RF, the USB lines and the long +3V3 runs (see "Things a human should look at").
9. **Go/no-go.** DRC is clean and Gerbers exist, but nothing gets ordered until a person has reviewed the Gerbers in a viewer (e.g. KiCad's GerbView) and items 1–8 are decided.

Not approved for fabrication until a human signs off.
