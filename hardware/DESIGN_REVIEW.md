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
8. Added a do-not-re-run warning to `tools/build_hardware.py` and `tools/build_pcb.py`. They generated revision A, and running either again would overwrite these edits.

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

*(Phase 4: DRC, netlist import, re-placement of U4, C11, Gerbers.)*
