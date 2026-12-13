# ESP32-S3 flight controller (new design)

## What this is, and what it is not

This is a new quadcopter flight-controller design: C++17 firmware (an error-state EKF fusing GPS and IMU, plus a cascaded PID), a desktop software-in-the-loop simulator that can record and replay sensor data, and a 2-layer 36 × 36 mm KiCad board (Rev B, routed, DRC clean) on the standard 30.5 × 30.5 mm M3 stack, with the GPS off-board on the mast, and a 3-inch Onshape frame for it (150 mm wheelbase, AUW 233.6 g, T/W 4.19 from CAD masses and EMAX's bench thrust). Rev A, the previous revision, is in git at tag `rev-a`.

It is **not** a record of a past build. Nothing here has flown, nothing has been flashed to a chip, and no board has been fabricated or ordered. Every number below comes from the desktop simulator, the unit tests or KiCad's checkers. None of it was measured on hardware.

## Architecture

```mermaid
flowchart LR
  subgraph Sensors
    IMU[ICM-42688-P<br/>SPI, icm42688.cpp]
    GPS[GPS module on mast, off-board<br/>UART via JST-GH, gps.cpp NMEA/UBX]
  end
  subgraph fc["library fc (portable C++17, no Arduino headers)"]
    GEO[geodesy.cpp<br/>LLA to local NED]
    EKF[ErrorStateEkf<br/>ekf.cpp, 15 error states]
    PIL[Pilot<br/>controller.cpp]
    MIX[X-quad mixer<br/>mixer.cpp]
    FS[flightStep<br/>flight.cpp]
  end
  IMU -- accel, gyro (body FRD) --> FS
  GPS -- GpsFix --> FS
  FS --> EKF
  FS --> GEO --> EKF
  EKF -- p, v, q, biases --> PIL --> MIX -- 4 motor commands --> PWM[PWM 1000-2000 us<br/>src/main.cpp only]
  MAIN[src/main.cpp<br/>ESP32-S3 loop] --> FS
  SIM[sim/simulate.cpp<br/>closed loop, --record, --replay] --> FS
```

Data flow, one step at a time:

1. **IMU sample** (`FlightInput.imu_fresh`). The EKF predicts: the bias-corrected accel and gyro integrate the nominal state (position, velocity, quaternion), and the 15×15 covariance propagates with F = I + A·dt.
2. **GPS fix** (`FlightInput.gps`). The first valid fix sets the local origin and aligns roll and pitch from the last accelerometer sample. Later fixes are converted to NED relative to that origin, checked by a chi-square gate, and applied with a Joseph-form update. The error estimate is injected into the nominal state and reset to zero.
3. **Control tick** (`FlightInput.run_control`). The pilot runs the cascade: position PID (with velocity feedforward) → velocity PID → desired acceleration, which with gravity sets thrust and a desired attitude → attitude P → body-rate setpoint → rate PID → torque. The mixer turns thrust plus torque into four motor commands, and `src/main.cpp` turns those into PWM.

`fc::flightStep(FlightState&, const FlightInput&)` in `include/fc/flight.hpp` is the only entry point. The ESP32-S3 loop and the simulator both call it, so the simulator exercises the same estimator and controller code the firmware would run. `src/main.cpp` is the only file that touches Arduino APIs.

## Design decisions

| Decision | Why | Alternative rejected |
| --- | --- | --- |
| **Error-state EKF, 15 states**: δp, δv, δθ, accel bias, gyro bias (3 each) | The error stays small, so the linearization holds. Attitude error is a 3-vector, which avoids a covariance over a unit-norm quaternion. Bias states let the filter coast through a GPS dropout without the drift a bias-free filter shows. | Full-state EKF on the quaternion (a 4×4 attitude block with a rank deficiency). UKF (more compute, harder to explain line by line). The original linear position filter plus complementary attitude filter (no biases, no attitude/position cross-covariance). |
| **Yaw gyro bias is left unobservable** | Without a magnetometer, yaw error only shows up in GPS position when the vehicle accelerates horizontally (the δv̇ = −R[a]ₓδθ coupling). In hover the specific force is along gravity, so a yaw error has no effect on position and neither does the z-gyro bias that drives it. Its variance simply stays large, and that is the correct answer. | Pretending to estimate it, or clamping its covariance, would make the filter overconfident in yaw. |
| **Quaternion nominal attitude** | No gimbal lock and cheap renormalization. The error is applied locally as q ← q ⊗ δq(δθ). | Euler angles: singular at ±90° pitch, with messier Jacobians. |
| **`float`, fixed-size `Mat<N,M>`, no heap** | The ESP32-S3 has a single-precision FPU and no hardware double. Sizes are known at compile time. The filter keeps P, F and its temporaries as members, so the 15×15 matrices don't land on the 8 KB Arduino loop stack. | Eigen (a big dependency for one filter). `double` (software-emulated on the S3). `new`/`std::vector` in the loop (fragmentation, unbounded time). |
| **Joseph-form update, then symmetrize** | P = (I−KH)P(I−KH)ᵀ + KRKᵀ stays symmetric positive-definite in float. The plain (I−KH)P form loses symmetry over long runs. | The plain form. |
| **Chi-square gate, threshold 16.27** | The innovation's Mahalanobis distance squared is χ² with 3 degrees of freedom if the filter is consistent. 16.27 is the 99.9 % point. The comment in `include/fc/config.hpp` records that the 99 % point (11.34) rejected two good sim fixes. | No gate (one 100 m outlier would yank the state). A fixed metre threshold (ignores how certain the filter currently is). |
| **Cascade structure and rates** | Position → velocity → attitude → rate, each inner loop faster in bandwidth than the one around it. The firmware constants are 1 kHz IMU polling (matching the IMU ODR), a 100 Hz control period and 400 Hz PWM (`include/fc/config.hpp`). These are scheduler constants. **None were timed on an ESP32-S3.** | One big state-feedback controller (harder to tune and explain). |
| **X-quad mixer** | Motors 0–3 are front-right, rear-right, rear-left, front-left. Roll and pitch torques come from the ±arm lever, yaw from the reaction torque, with diagonal motors spinning the same way (`src/mixer.cpp`, `testMixer`). | A plus layout: same maths, but the common frames are X. |
| **ESP32-S3 over RP2040** | The S3 has a single-precision FPU, native USB and several UARTs. The RP2040's Cortex-M0+ has no FPU, which would make a float 15-state filter slow. | RP2040 (no FPU). Two MCUs (more board and more firmware for no gain at this stage). |
| **ICM-42688-P over MPU-6050** | SPI, a 1 kHz data path with an interrupt pin, low noise, and still in production. | MPU-6050: older, I²C only, end-of-life and often counterfeit. |
| **GPS off-board on the mast (Rev B)** | A u-blox M8N-class mast module with UART, NMEA and UBX NAV-PVT, on a latching JST-GH 6-pin in Pixhawk order (+3V3, TX, RX, SCL, SDA, GND). The 36 × 36 mm board has no room for a NEO module, U.FL and a 50 Ω line, and the antenna works better up on the mast, away from motor wires and the ESP32 radio. SCL/SDA go to IO2/IO1 with pull-ups for the module's compass. | Rev A's NEO-M8N on board with a U.FL (does not fit 36 × 36). A chip-antenna GPS on board (no room, noisier spot). |
| **30.5 × 30.5 mm M3 stack, 36 × 36 mm board, 4-in-1 ESC (Rev B)** | The standard stack pattern, so frames and 4-in-1 ESCs bolt on without adapters. One JST-SH 6-pin (GND, M1–M4, NC) replaces four 3-pin motor headers and no longer sends +3V3 to the ESC. | Rev A's 84 × 124 mm board with odd holes. Solder pads for the ESC (desolder every teardown). |
| **Power path (fixed in phase 3)** | 2S LiPo and USB VBUS are diode-ORed (SS14 Schottkys) into a TPS62160 wide-input buck that makes 3.3 V. Revision A used a TLV62569, a 5.5 V-max part that an 8.4 V pack would have destroyed. ERC can't catch a rating error; the datasheet review did. Details and evidence are in `hardware/DESIGN_REVIEW.md`. | Keeping the 5.5 V part and limiting the board to 1S/USB (still listed as a human decision). |
| **2-layer board, three net classes** | It's cheap, and in Rev B enough for one MCU module, one IMU and a buck with parts on both sides. GND is poured on both sides. The high-current input nets (VBAT, VBUS, VIN_BUCK, SW) target 0.5 mm tracks; where the router had to neck them to 0.2 mm (all of VIN_BUCK), 0.2 mm still carries ≈ 0.74 A against a ≈ 0.43 A worst case (IPC-2221, table in `hardware/DESIGN_REVIEW.md`). +3V3 and GND use 0.3 mm, because both land on the IMU's 0.28 mm pads at a 0.5 mm pitch where 0.5 mm track can't fit, and 0.3 mm still carries about 1 A. Signals use 0.2 mm track and 0.2 mm clearance, above typical budget-fab minimums. | 4 layers (solid ground under the IMU and ESP32, more cost). Rev A needed a stackup decision for its GPS 50 Ω line; Rev B has no RF line on the board, and Freerouting completed Rev B on 2 layers. |
| **Autoroute with Freerouting, then fix in KiCad** | `hardware/autoroute.py` exports Specctra DSN through the pcbnew Python API, runs Freerouting headless and imports the SES. It's scripted and repeatable, and the net-class widths travel into the DSN. KiCad DRC is the final judge. For Rev B the script passes KiCad's 0.3 mm edge clearance and 0.2 mm neck width to the router, so its result passed DRC with no copper fixes; `hardware/post_route_fixes.py` only adds the GND pours and clears silkscreen. (Rev A needed 7 errors and 4 unconnected fixed by hand-written scripts.) | Hand-routing 78 connections (slow, and the 0.5 mm-pitch LGA fan-out is easy to get wrong). KiCad's built-in router has no headless autoroute. |
| **CSV replay format with `%.9g`/`%.17g`** | Nine significant digits round-trip any IEEE float exactly, and 17 any double, so text → float gives back the same bits. That's what makes record → replay byte-exact. CSV opens in any tool. | Binary logs: exact but unreadable, with no size benefit at this scale. |

## How to run

Everything at once:

```bash
bash scripts/check.sh
```

It runs these steps in order and prints a PASS/FAIL/SKIP table. It exits non-zero if any step fails:

| Step | Command |
| --- | --- |
| build | `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j` |
| ctest | `ctest --test-dir build --output-on-failure` (unit tests, `fc_sim --assert`, replay round trip) |
| sim | `./build/fc_sim --assert` |
| pio | `pio run -e esp32-s3-devkitc-1` (SKIP if `pio` is missing) |
| erc | `bash hardware/check_erc.sh` (SKIP if `kicad-cli` is missing) |
| drc | `bash hardware/check_drc.sh` (SKIP if `kicad-cli` is missing) |

`fc_sim` flags (run from the repo root, because outputs go to `sim/output/`):

| Flag | What it does | Output |
| --- | --- | --- |
| *(none)* | 60 s closed-loop scenario | `sim/output/metrics.txt`, `sim/output/log.csv` (a 2 Hz summary) |
| `--assert` | Same run, and exits 1 if a regression check fails | same |
| `--trace` | Also prints truth, estimate and setpoint twice per simulated second | stdout |
| `--record` | Also logs every `flightStep` input and output | `sim/output/sensors.csv`, `sim/output/estimates_live.csv` |
| `--replay <csv>` | Feeds a sensor CSV through a fresh `FlightState`, open loop | `sim/output/estimates_replay.csv` |

The `replay` ctest records a run, replays it, and requires `estimates_live.csv` and `estimates_replay.csv` to be identical byte for byte (`test/replay_roundtrip.cmake`). A recorded log from real hardware would replay the same way if it is written in the `sensors.csv` column layout (the header is in `sim/simulate.cpp`).

Firmware: `pio run -e esp32-s3-devkitc-1` **only compiles**. Never run an upload target; nothing in this repo is meant to be flashed.

Hardware:

- `bash hardware/check_erc.sh`: fails on any schematic ERC error.
- `bash hardware/check_drc.sh`: fails on any DRC error, unconnected item or schematic-parity issue.
- `bash hardware/check_revb.sh`: the full Rev B gate. Layout, ERC, DRC, fab outputs newer than the PCB, Edge_Cuts Gerber ≤ 36 × 36 mm, design review states 0 errors, then `scripts/check.sh`.
- `bash hardware/check_revb_layout.sh`: Rev B placement gate. ERC, a 36 × 36 mm outline, four M3 holes at centre ±15.25 mm, courtyards inside the outline, no GPS/RF parts on board, the JST-GH GPS connector's nets, and DRC with schematic parity (unconnected allowed). Includes a self-test that a 1 mm hole shift is caught.
- Re-run placement: `python3 hardware/place_revb.py` (rewrites footprint positions).
- BOM: `hardware/out/bom.csv`. Every MPN is tagged `VERIFY`.
- Schematic PDF: `hardware/kicad/renders/schematic.pdf`. Board renders: `pcb-top.png`, `pcb-bottom.png`.
- Gerbers, Excellon drill (PTH/NPTH) and maps, pick-and-place: `hardware/out/`. Regenerate with `bash hardware/export_fab.sh`. Rev A's are in git at tag `rev-a`.
- Re-route (rewrites the board): `python3 hardware/autoroute.py --passes 200`, then check DRC; `hardware/post_route_fixes.py` refuses to run on a different routing (see `hardware/DESIGN_REVIEW.md`). This needs Java 25+ and `hardware/tools/freerouting-2.6.0.jar`, which isn't committed. Download it from the Freerouting v2.6.0 GitHub release and check its SHA-256: `a2929fe37767a71d119f52ac99a1615a9aa2b0538742fa514ddafd72a7785729`.

CI (`.github/workflows/ci.yml`) has three jobs: desktop build and ctest, a PlatformIO compile, and ERC/DRC in the `kicad/kicad:9.0` container. The workflow has only been checked to parse as YAML. It hasn't been run on GitHub.

## Simulation results

These are **desktop simulation results** from a fresh `./build/fc_sim --assert` run with a fixed random seed (`0xA5A501`). They repeat exactly from run to run on this machine. They are not flight results. The source is `sim/output/metrics.txt`.

Scenario (from `sim/simulate.cpp`): a 60 s closed loop with a 1 kHz plant step, 200 Hz IMU, 100 Hz control and 5 Hz GPS. IMU noise is 0.05 m/s² and 0.002 rad/s with constant biases. GPS noise is 1.2 m horizontal and 2.5 m vertical. There's one injected 100 m north outlier at t = 10 s, and GPS is removed from t = 20 s to t = 35 s. The vehicle hovers at 8 m, then flies a slow horizontal path. Plant parameters are in `sim/plant.hpp` and `VehicleConfig`; none were measured on an airframe.

| Metric (`metrics.txt` key) | Value |
| --- | --- |
| Fused position RMS vs truth at GPS epochs (`rms_pos_fused_at_gps_m`) | 0.955078 m |
| Raw GPS RMS vs truth, same epochs, outlier excluded (`rms_pos_raw_gps_m`) | 3.12358 m |
| Fused position RMS during the 15 s dropout (`rms_pos_fused_dropout_m`) | 2.35322 m |
| Max fused position error during the dropout (`max_pos_fused_dropout_m`) | 4.35824 m |
| Tracking RMS, truth vs waypoint, whole run (`rms_track_m`) | 1.67314 m |
| Tracking RMS while GPS is available (`rms_track_with_gps_m`) | 1.28743 m |
| Tracking RMS before the dropout (`rms_track_before_dropout_m`) | 1.04367 m |
| Tracking RMS during the dropout (`rms_track_dropout_m`) | 2.49503 m |
| Minimum altitude (`min_altitude_m`) | 5.15041 m |
| GPS fixes accepted / rejected (`gps_accepted`, `gps_rejected`) | 223 / 1 |
| Injected outliers rejected (`outliers_rejected`) | 1 |

`metrics.txt` also holds a desktop predict-throughput benchmark and the wall time. Those change on every run with machine load, so they are not quoted here. They say nothing about an ESP32 loop rate anyway.

## Hardware status

KiCad 9 project in `hardware/kicad/`. **Rev B: schematic, placement and routing done; Gerbers exported.** Rev A (routed, 84 × 124 mm, DRC clean, Gerbers exported) is in git at tag `rev-a`.

- **ERC: 0 errors, 0 warnings.**
- **Board:** 36.0 × 36.0 mm, 2 layers, GND poured both sides, four 3.2 mm NPTH M3 holes on the 30.5 × 30.5 mm stack pattern with a 3.5 mm copper keepout. Routed by Freerouting 2.6.0 (completed at pass 24, 50 vias).
- **DRC:** 0 errors, 0 warnings, 0 unconnected, 0 schematic-parity issues. `bash hardware/check_revb.sh` passes.
- **Off-board:** the GPS (now on the mast, JST-GH 6-pin). **On board:** ESP32-S3-WROOM-1 (antenna at the top edge with a keepout), ICM-42688-P near the centre, TPS62160 buck, diode-OR, USB-C, JST-PH battery input, JST-SH ESC and debug connectors.

[`hardware/DESIGN_REVIEW.md`](hardware/DESIGN_REVIEW.md) starts with "Rev B changes" (each choice, why, and what was rejected). Open items:

- **Before any order:** the checklist at the end of the Rev B section in `hardware/DESIGN_REVIEW.md` (MPNs, IMU land, antenna keepout, JST-GH pinout against the chosen GPS, fab capabilities).
- **Antenna:** metal standoffs in H1/H2 sit beside the ESP32 antenna; nylon would detune it less. Espressif's 15 mm edge clearance can't fit on 36 mm.
- **ESC cable:** J4 is GND, M1–M4, NC. 4-in-1 ESC pinouts differ by vendor, so the cable must be made or checked for the actual ESC. Also confirm the ESC accepts 3.3 V PWM.
- **IMU:** sits under the ESP32 module (heat → gyro bias drift). Check the LGA land and pin 1 against TDK DS-000347.
- **Power and protection (from Rev A, still open):** confirm the TPS62160 against TI's datasheet, raise the ESP32 bulk cap to 22 µF, add USB ESD protection and a VBUS fuse.
- **Parts:** every MPN in the BOM is tagged `VERIFY`. Nothing is ordered.
- **Sim vehicle vs Rev B (not changed on purpose):** `VehicleConfig.thrust_max_n = 4.2f` in `include/fc/config.hpp` is above the 2.40 N (245 gf) an EMAX 1404 makes on 2S. The same struct also still says `mass_kg` 0.60 and `arm_m` 0.09, not Rev B's 233.6 g and 75 mm. Changing them would shift every sim metric in this README and on the website, and the gains were tuned against the current plant, so it's left as a separate decision: retune and re-quote the metrics in one step, or keep the sim as an abstract design point.

## Mechanical (Onshape frame)

**Rev B frame:** 150 mm wheelbase (`arm_length` 75 mm), 3-inch props, 56 × 56 mm top and 90 × 64 mm bottom carbon plates with the 30.5 × 30.5 mm M3 stack holes, a 9 × 9 mm M2 pattern for EMAX ECO Micro 1404 motors, and a GPS mast with a 30 × 30 mm pad. Onshape measures 0 feature errors, a 29.87 mm prop-to-prop gap and 11.53 mm prop-to-frame clearance. **AUW 233.6 g, T/W 4.19** with 245 gf per motor (EMAX's 2S bench figure); 117 g of that AUW is estimates. Details, the Rev A comparison and design choices are in [`mechanical/README.md`](mechanical/README.md).

- `bash mechanical/check_revb.sh`: read-only gate. It measures the regenerated Onshape solids, writes `mechanical/revb-report.json`, renders `mechanical/frame-revb-iso.png` and checks that `mechanical/README.md` quotes the report.
- Rebuild: `cd mechanical/onshape && python3 build.py --reuse --rebuild` (keys from `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY`). Rev A is the Onshape version `Rev A` in the same document.
- `mechanical/sizing-study.md` is the desk study that set the Rev B targets.

## Limitations

- Nothing has run on hardware. No GPIO, SPI, UART, PWM or loop timing has been measured.
- There are no flight logs. Noise densities and PID gains were set against the simulator's own noise model and plant.
- The Rev B frame is CAD only. Bought-part masses are mostly estimates, and the 245 gf thrust is a static bench figure.
- There is no magnetometer, so yaw and the z-gyro bias drift in hover. At rest, horizontal accel bias and roll/pitch error look alike to GPS, and the filter only separates them during manoeuvres.
- The GPS measurement noise is a fixed config value, not the receiver's reported hAcc/vAcc.
- The plant treats thrust as linear in command and ignores propeller aerodynamics.
- The replay format carries `flightStep` inputs only. There's no logger on the firmware side yet that writes it.

## Design Q&A

1. **Why an error-state EKF and not a full-state one?** The error state is small, so the linearization is accurate. Attitude error is a 3-vector, so P has no unit-norm constraint to fight. The nominal quaternion carries the large motion exactly.
2. **What happens to P during a GPS dropout?** Only predict runs, so process noise keeps adding to P and the position and velocity variances grow every step. `testEkfDropoutCovariance` checks that the position trace grows monotonically. When GPS returns, the larger P gives a larger Kalman gain, so the first fixes pull the state back hard.
3. **How was the gate threshold chosen?** If the filter is consistent, the squared Mahalanobis distance of a 3-D innovation is χ²(3). 16.27 is the 99.9 % point. 11.34 (99 %) rejected two good sim fixes. The sim's 100 m outlier is rejected (`outliers_rejected 1`).
4. **How do you know the Jacobian is right?** `testEkfJacobian` perturbs each of the 15 error states by ±ε, pushes the perturbed nominal state through the real predict, takes central differences, and requires them to match the analytic F within 2e-3.
5. **Why is replay byte-exact?** Inputs are written with `%.9g` (floats) and `%.17g` (doubles), which round-trip exactly. Replay calls the same deterministic `flightStep` on a fresh state, and outputs use the same formatter, so identical bits in give identical text out. The `replay` ctest compares the files byte for byte. Changing one input value by more than a float ulp makes them differ.
6. **Why can't you estimate the yaw gyro bias?** With no magnetometer, yaw only couples into position through horizontal acceleration. In hover that coupling is zero, so the z-bias has no effect on any measurement.
7. **Why Joseph form?** It is symmetric positive-definite by construction even with a suboptimal gain or float rounding. The plain (I−KH)P form isn't. The code also symmetrizes P after each step, and `testEkfCovarianceHealth` checks it stays healthy.
8. **What does flightStep buy you?** One function holds the whole estimator-plus-controller path. The firmware and the simulator both call it, so a passing sim run tests the code that would fly, not a copy of it.
9. **What DRC errors were fixed in Rev A, and how?** (Rev A, the previous revision.) After the netlist import there were 51 errors (clearance, hole clearance, solder-mask bridges) from a stale bottom GND-pour fill. Refilling the zone cleared them, with no rules relaxed. The top-side GND pour cleared 56 dangling-via warnings. After autorouting, KiCad found what Freerouting missed. Freerouting treated the GND pour as a plane that reaches every GND pad, but on U2's 0.5 mm pitch it can't. A 0.25 mm strap under the chip between the pad rows ties those pads to ones the pour does reach. Freerouting also necked IMU_SCK to 0.15 mm; moving a via and re-running the jog fixed that. Small GND pads where only one thermal spoke fit got a solid connection instead of a lower spoke rule.
10. **What real schematic error did review find that ERC missed?** Revision A fed an 8.4 V 2S pack into a 5.5 V-max buck. ERC checks connectivity, not ratings. The fix was a wide-input TPS62160 behind a Schottky diode-OR of the battery and USB.
11. **Why 36 × 36 mm and a 30.5 × 30.5 mm M3 stack?** 30.5 mm is the common stack pattern for 3- to 5-inch frames and 4-in-1 ESCs, so the board, the ESC and the frame bolt together on four M3 columns with no adapter plate. 36 mm is the usual outline for that pattern: the hole centres sit 2.75 mm from each edge. Rev A, the previous revision, was 84 × 124 mm with its own hole pattern, which only fit a frame built for it. Rejected: the 20 × 20 mm M2 stack (its boards are about 25 × 25 mm, and the 18 × 25.5 mm ESP32-S3-WROOM-1 module alone would fill one).
12. **Why move the GPS off the board, and why JST-GH?** A NEO module, U.FL and a 50 Ω line don't fit on 36 × 36 beside the ESP32 module. Up on the mast, 65 mm above the top plate, the patch also sits away from the motor wires, ESC and the ESP32's own 2.4 GHz radio. JST-GH latches, so the cable can't vibrate out, and mast GPS modules already use a GH 6-pin in Pixhawk order (+3V3, TX, RX, SCL, SDA, GND). Rejected: JST-SH (no latch), soldered wires (can't swap the module), a chip-antenna GPS on board (no room, noisy spot).
13. **Why still 2 layers?** Freerouting completed every net on 2 layers and KiCad DRC agrees. The only reason the previous revision considered 4 layers was the GPS 50 Ω RF line, which is now off the board. 4 layers would give a solid ground under the IMU and ESP32 but cost more per prototype run; GND pours on both sides get part of that benefit.
14. **Why did Rev B route with no DRC fixes when Rev A needed seven?** The Specctra DSN doesn't carry KiCad's 0.3 mm copper-to-edge rule or its 0.2 mm minimum width, so Freerouting violated both. `hardware/autoroute.py` now passes them explicitly (`copper_to_edge_clearance_um=310`, `neck_width_um=200`), so whatever Freerouting produces already meets KiCad's rules. `post_route_fixes.py` only adds the GND pours and moves silkscreen.
15. **Why a 150 mm wheelbase?** The 56 × 56 mm top plate (36 mm board plus 10 mm margin) sets the minimum. At 75 mm arms, 3-inch props clear each other by 29.87 mm and the top plate by 11.53 mm, both measured in Onshape. About 70 mm arms would cut the plan clearance to the top plate to about 2 mm. Shorter arms also mean less mass and inertia.
16. **How is T/W 4.19 computed, and how much do you trust it?** 4 × 245 gf / 233.6 g. The 245 gf is EMAX's own static bench figure for the ECO Micro 1404 6000KV on a Gemfan 3028 at 8 V, full throttle. The frame mass is Onshape volume × handbook density; 117.0 g of the AUW is estimates (battery, ESC, FC, GPS, hardware). If the estimates come in 15 g heavy, T/W is 3.94. In flight, with the pack sagging, it will be lower than the bench number either way.
17. **Why not update `thrust_max_n` to match the 1404?** It would change every sim metric quoted here and on the website, and the PID gains were tuned against the current plant. It's an open item: retune and re-quote in one step, or keep the sim as an abstract design point.
