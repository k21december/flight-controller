# Flight controller design review, revision A → A.1 (schematic)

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

Phase 4, 2026-12-12. Every board read and edit went through the `kicad-pcb` MCP tools. **Status: placed, not routed. DRC is not clean.**

### DRC counts

| | Old report (rev A) | Phase-4 start (after netlist import) | Now |
|---|---|---|---|
| Errors (excluding unconnected) | 56 | 51 | **5** (starved thermal, U2) |
| Warnings | 149 | 68 | **10** (silkscreen) |
| Unconnected pads | 74 | 101 | **78** |

The phase-4 start broke down as 18 hole clearance, 16 clearance, 16 solder-mask bridge and 1 items-not-allowed, all against the **stale fill of the B.Cu GND zone**. The warnings were 56 dangling vias, 2 dangling tracks, 6 silk overlap and 4 silk over copper. The old 205-violation report (shorts, crossings, co-located holes, courtyard overlap) came from routing that the previous commit had already cleared, so it no longer applied.

### What was changed and why

1. **`update_pcb_from_schematic`** against the A.1 schematic. 157 pads bound, no net changes left over. U4 (TPS62160 MSOP-8) and C11 were already on the board from commit b2a5bae.
2. **Mounting holes restored.** The update with `delete_stale` removed the four M2 holes. They aren't in the schematic and weren't flagged board-only. I put them back at their original positions (6,8), (78,8), (6,100), (78,96) as H1–H4. If they ever get added as schematic symbols, a future `delete_stale` won't remove them.
3. **Removed the 19 leftover track segments** from the old routing. The 61 GND stitching vias stay. With a pour on both sides they tie the two ground planes together and no longer dangle.
4. **Refilled the B.Cu GND zone.** The stale fill caused all 51 starting errors. Nothing was suppressed and no rule was changed.
5. **Added a GND pour on F.Cu** (0.3 mm zone clearance, thermal relief). On a 2-layer board with no inner plane, pouring ground on both sides gives the shortest return paths. It also connects the SMD GND pads to the stitching vias. This cleared all 56 dangling-via warnings and cut the unconnected count from 110 to 78.
6. **Antenna keepout.** The two keepout zones over the ESP32-S3 antenna (x 12–64, y 0.2–29.2, tracks, vias, pads and pours not allowed) are unchanged. Both pours respect them, and DRC reports no items-not-allowed.

### Net classes (in `flight-controller.kicad_pro`)

| Class | Nets | Track | Clearance | Via |
|---|---|---|---|---|
| Power | VBAT, VBUS, VIN_BUCK, SW, +3V3, GND | 0.5 mm | 0.2 mm | 0.8 / 0.4 mm |
| Default | all signals | 0.2 mm | 0.2 mm | 0.7 / 0.3 mm |

The reasoning: 0.5 mm of 1 oz outer copper carries roughly 1.2–1.5 A at a 10 °C rise (IPC-2221 estimate). That covers the buck input and the ESP32's Wi-Fi TX peaks of about 0.5 A with margin. 0.2 mm track and 0.2 mm clearance (about 8 mil) sit well above the usual 2-layer budget-fab minimum of 0.127 mm (5 mil), so the board doesn't depend on a fab's tightest process. The board rule minima are unchanged (clearance 0.2, track 0.2, hole clearance 0.25, copper-to-edge 0.3). GPS_RF has no controlled-impedance class yet (see below).

### Placement checks

- **IMU vs buck:** U2 (36, 57.6) is about 58 mm from L1 (74.2, 101). The ESP32 module and the GPS sit between them.
- **Buck hot loop:** C1 (input, 63.4/101) is about 4.6 mm centre-to-centre from U4 (68/101.3), with C2 and L1 right beside the SW pin. When routing, keep C1's VIN→PGND loop on F.Cu with no vias. Moving C1 about 1.5 mm closer to U4 would help.
- **Courtyards:** DRC reports no courtyard overlaps and no co-located holes.

### Why it is not routed

`autoroute_pcb` needs Java 25+ (Freerouting), and this machine has no JVM. Installing one would mean writing outside the project folder, which this phase's rules forbid. Hand-routing 78 connections, including 0.5 mm-pitch LGA fan-out, USB differential pairs and the GPS RF line, with blind coordinate-by-coordinate `add_trace` calls wasn't feasible to do well in this session. A bad hand route is worse than none. **No Gerbers or drill files were exported**, because Gerbers of an unrouted board are only good for a wrong order.

### Remaining violations (from `kicad/drc.rpt`)

Errors, to be fixed during routing:

| Type | Item | Location (mm) | Reason / fix |
|---|---|---|---|
| starved_thermal | U2 pad 2 GND | 34.84, 57.35 | The 0.5 mm-pitch LGA pad only fits 1 of the 2 required spokes. Fix: route the pad to a GND via with a short trace. Don't lower the spoke count. |
| starved_thermal | U2 pad 3 GND | 34.84, 57.85 | same |
| starved_thermal | U2 pad 6 GND | 36.00, 58.51 | same |
| starved_thermal | U2 pad 7 GND | 36.50, 58.51 | same |
| starved_thermal | U2 pad 9 GND | 37.16, 57.85 | same (also confirm pin 9 is GND per DS-000347) |

Unconnected (78), by net: GND 35 (mostly pads whose pour connection is blocked or needs a via, plus the U2 pads), +3V3 26, VIN_BUCK 4, EN 4, IO0 3, and 2 each for VCC_RF, VBUS, USB_DP, USB_DM, IMU_CS, GPS_RF and FB. That leaves 1 each for VBAT, SW, USB_DP_MCU, USB_DM_MCU, USB_CC1, USB_CC2, M1–M4, LED, LED_A, IMU_SCK/MOSI/MISO/INT, GPS_TX/RX/RST/SAFE/DSEL/TP, DBG_TX and DBG_RX. Every signal net still needs routing. Positions are listed in `kicad/drc.rpt`.

Warnings (cosmetic, silkscreen only, no effect on copper; tidy them after routing):

| Type | Items | Location (mm) |
|---|---|---|
| silk_over_copper | L2 reference | 73.05, 63.40 |
| silk_over_copper | R4 reference | 34.57, 110.60 |
| silk_over_copper | R6 reference | 71.53, 105.00 |
| silk_over_copper | R11 reference | 76.00, 75.43 |
| silk_overlap | R7 ref / C3 ref | 15.60, 34.73 |
| silk_overlap | C8 ref / C9 silk | 56.50, 74.23 |
| silk_overlap | R1 silk / R4 ref | 34.52, 111.44 |
| silk_overlap | R5 ref / R6 ref | 72.40, 105.63 |
| silk_overlap | D1 silk / D2 ref | 61.01, 101.85 |
| silk_overlap | R11 ref / R13 silk | 76.00, 75.43 |

KiCad clips silkscreen over exposed copper at plot time, so these don't create a manufacturing defect. They do make the reference designators harder to read.

### Outputs from this phase

- `out/flight-controller-pos.csv`: pick-and-place for 43 parts (the holes are excluded). It's valid now, since it depends on placement only.
- `kicad/renders/pcb-top.svg`, `pcb-bottom.svg`: unrouted placement. (The stale rev A `pcb-top.png` was removed in phase 5.)
- `kicad/drc.rpt`: `kicad-cli pcb drc --severity-all`.
- `check_drc.sh`: exits non-zero on any error or unconnected pad. **It currently fails, and that's correct.**

### Next steps to finish the PCB

1. Install Java 25+ (with the owner's OK) and run `autoroute_pcb`, or route by hand in KiCad. Route the USB pair (USB_DP/DM, 90 Ω differential) and GPS_RF (50 Ω coplanar waveguide over GND, short, no vias) by hand first, then mark them fixed before autorouting.
2. Fan out the U2 GND pads with traces to vias, refill, and run `bash hardware/check_drc.sh` until it exits 0.
3. Only then export Gerbers and drill files into `out/gerbers/` and zip them.

### Needs a human decision (PCB)

1. **Fab choice.** The rules used are 0.2 mm track and space, 0.3 mm minimum drill, 0.7 mm via diameter, 0.3 mm copper-to-edge, 1.6 mm FR-4 and 1 oz copper. Confirm the chosen fab's 2-layer capabilities are at or below these numbers (typical budget fabs: 0.127 mm track and space, 0.2–0.3 mm drill), and decide whether GPS_RF needs a controlled-impedance stackup.
2. **IMU land and pin 1.** Check the `fc:ICM-42688-P_LGA-14` pad sizes, the 0.5 mm pitch, the pin-1 corner and the pin-9/RESV handling against TDK DS-000347 (package drawing and pin table) before routing the fan-out.
3. **GNSS antenna and RF match.** U.FL J3 → L2/C10 bias network → NEO-M8N RF_IN. Decide between an active and a passive antenna, the series current limit (u-blox reference: 10 Ω), and the 50 Ω trace geometry for the actual stackup. The current trace is unrouted, not designed.
4. **ESC signal level.** M1–M4 are 3.3 V PWM straight from the ESP32. Confirm the ESCs accept a 3.3 V logic high. Most BLHeli/DShot ESCs do, but some older PWM ESCs want 5 V and would need a level shifter. Also see item 4 above (+3V3 on header pin 2).
5. **Mounting holes and frame fit.** The four M2 holes at (6,8), (78,8), (6,100), (78,96) aren't on a symmetric pattern, and the bottom two differ by 4 mm. Confirm the hole pattern against the target frame (common stacks are 30.5×30.5 mm or 20×20 mm, which this 84×124 mm board doesn't fit) before routing near them.
6. **Assembly.** U2 is a 14-pin LGA with no visible leads, so it needs stencil and reflow, plus X-ray or a functional test after. It can't be hand-soldered with an iron. The ESP32 module's GND pad also needs reflow or hot air. Decide between fab assembly and in-house assembly.
7. **Go/no-go.** The board isn't routed, so no Gerbers exist. Nothing gets ordered until routing is done, `check_drc.sh` exits 0, and a person has reviewed the Gerbers in a viewer.

Not approved for fabrication until a human signs off.
