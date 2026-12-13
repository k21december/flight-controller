# ESP32-S3 flight controller (new design)

## What this is, and what it is not

This is a new quadcopter flight-controller design: C++17 firmware (an error-state EKF fusing GPS and IMU, plus a cascaded PID), a desktop software-in-the-loop simulator that can record and replay sensor data, and a 2-layer KiCad board.

It is **not** a record of a past build. Nothing here has flown, nothing has been flashed to a chip, and no board has been fabricated or ordered. Every number below comes from the desktop simulator, the unit tests or KiCad's checkers. None of it was measured on hardware.

## Architecture

```mermaid
flowchart LR
  subgraph Sensors
    IMU[ICM-42688-P<br/>SPI, icm42688.cpp]
    GPS[NEO-M8N<br/>UART, gps.cpp NMEA/UBX]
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
| **u-blox NEO-M8N** | Common 3.3 V module with UART, NMEA and UBX NAV-PVT, and a navigation rate high enough for a correction step. | NEO-M9N: newer, but not checked against this footprint. |
| **Power path (fixed in phase 3)** | 2S LiPo and USB VBUS are diode-ORed (SS14 Schottkys) into a TPS62160 wide-input buck that makes 3.3 V. Revision A used a TLV62569, a 5.5 V-max part that an 8.4 V pack would have destroyed. ERC can't catch a rating error; the datasheet review did. Details and evidence are in `hardware/DESIGN_REVIEW.md`. | Keeping the 5.5 V part and limiting the board to 1S/USB (still listed as a human decision). |
| **2-layer board, three net classes** | It's cheap and enough for one MCU, one IMU and one GPS. GND is poured on both sides. The high-current input nets (VBAT, VBUS, VIN_BUCK, SW) use 0.5 mm tracks. +3V3 and GND use 0.3 mm, because both land on the IMU's 0.28 mm pads at a 0.5 mm pitch where 0.5 mm track can't fit, and 0.3 mm still carries about 1 A. Signals use 0.2 mm track and 0.2 mm clearance, above typical budget-fab minimums. | 4 layers (better RF reference, more cost). The GPS_RF 50 Ω line still needs a human to set the stackup. |
| **Autoroute with Freerouting, then fix in KiCad** | `hardware/autoroute.py` exports Specctra DSN through the pcbnew Python API, runs Freerouting headless and imports the SES. It's scripted and repeatable, and the net-class widths travel into the DSN. KiCad DRC is the final judge: Freerouting reported 0 violations, but KiCad found 7 errors and 4 unconnected pads, which `hardware/post_route_fixes.py` fixes. | Hand-routing 78 connections (slow, and the 0.5 mm-pitch LGA fan-out is easy to get wrong). KiCad's built-in router has no headless autoroute. |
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
- `bash hardware/check_drc.sh`: fails on any DRC error or unconnected pad.
- BOM: `hardware/out/bom.csv`. Every MPN is tagged `VERIFY`.
- Pick-and-place: `hardware/out/flight-controller-pos.csv`.
- Schematic PDF: `hardware/kicad/renders/schematic.pdf`. Placement renders: `pcb-top.svg`, `pcb-bottom.svg`.
- Gerbers and Excellon drill files (separate PTH/NPTH): `hardware/out/`. They're for review only; nothing is ordered.
- Re-route (rewrites the board): `python3 hardware/autoroute.py`, then redo the fixes (see `hardware/DESIGN_REVIEW.md`). This needs Java 25+ and `hardware/tools/freerouting-2.6.0.jar`, which isn't committed. Download it from the Freerouting v2.6.0 GitHub release and check its SHA-256: `a2929fe37767a71d119f52ac99a1615a9aa2b0538742fa514ddafd72a7785729`.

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

KiCad 9 project in `hardware/kicad/`. Counts are from fresh runs today:

- **ERC: 0 errors, 0 warnings.**
- **DRC: 0 errors, 0 unconnected, 2 warnings. `check_drc.sh` passes.** Schematic parity is clean.
  - The board is routed. Freerouting did the bulk of it; then KiCad DRC found 7 errors and 4 unconnected pads, all at the IMU (U2) and a few small GND pads, and those were fixed by hand through the pcbnew API with no rule loosened. `hardware/DESIGN_REVIEW.md` has the table.
  - The 2 warnings are `lib_footprint_mismatch` on U1 and J3. pcbnew saves those footprints' keepouts as `F.Cu B.Cu` instead of the library's `*.Cu`. They're harmless.

Phase 4 synced the PCB to the A.1 schematic and cleared 51 errors caused by a stale GND fill. Phase 6 routed the board and exported Gerbers and drill files.

[`hardware/DESIGN_REVIEW.md`](hardware/DESIGN_REVIEW.md) has the evidence. Its "Needs a human decision" lists boil down to:

- **Power and protection:** confirm the TPS62160 choice against TI's datasheet, raise the ESP32 bulk cap to 22 µF, add USB ESD protection and a VBUS fuse, and consider routing the regulator's PG pin to a GPIO.
- **Motor header pin 2 carries +3V3.** An ESC with its own BEC would back-feed it. The recommendation is to leave it unconnected. Also confirm the ESCs accept 3.3 V PWM.
- **GPS:** a current limit on the active-antenna supply, an active vs passive antenna, the 50 Ω RF trace geometry for the real stackup (it's currently a 0.2 mm autorouted track), and an optional backup supply for hot starts.
- **Routing:** accept the autorouted copper or hand-tidy it (GPS_RF, USB, the long +3V3 runs), and accept or rework the solid GND pad connections on U4, C5 and C10.
- **IMU:** check the LGA land, pin 1 and the RESV/pin-9 handling against TDK DS-000347. The part needs stencil and reflow.
- **Parts and fab:** verify all MPNs (flash/PSRAM variant, inductor saturation current), confirm the fab's capabilities, and check the mounting holes against a real frame (they aren't symmetric).
- **Go/no-go:** DRC is clean and Gerbers exist. Nothing is ordered until a person has reviewed the Gerbers and the items above are decided.

## Mechanical (Onshape frame)

`mechanical/onshape/` builds a parametric frame Part Studio through the Onshape REST API (`build.py`, `frame.py`; keys come from `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY` in the environment). `python3 check.py` (run from `mechanical/onshape`) is read-only. It measures prop clearances, part volumes, the GPS mast bounds and the variables, renders `mechanical/frame-iso.png`, and writes `mechanical/check-report.md`. Bought-part masses in that report are catalogue assumptions, not weighed parts.

`mechanical/sizing-study.md` is a desk study, with no CAD changes. The only manufacturer 2S table I found for a 1404 on a 3-inch prop (EMAX ECO Micro 1404 6000KV) gives 245 gf per motor at 8 V. That puts the current frame at T/W 2.89, not 4.64, and shows `thrust_max_n = 4.2` is optimistic. The study also sizes a 30.5 mm stack frame: 150 mm wheelbase, about 238 g AUW, T/W about 4.1.

## Limitations

- Nothing has run on hardware. No GPIO, SPI, UART, PWM or loop timing has been measured.
- There are no flight logs. Noise densities and PID gains were set against the simulator's own noise model and plant.
- The PCB is autorouted. DRC is clean, but nobody has reviewed the copper by eye or designed the GPS_RF line for 50 Ω.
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
9. **What DRC errors were fixed, and how?** After the netlist import there were 51 errors (clearance, hole clearance, solder-mask bridges) from a stale bottom GND-pour fill. Refilling the zone cleared them, with no rules relaxed. The top-side GND pour cleared 56 dangling-via warnings. After autorouting, KiCad found what Freerouting missed. Freerouting treated the GND pour as a plane that reaches every GND pad, but on U2's 0.5 mm pitch it can't. A 0.25 mm strap under the chip between the pad rows ties those pads to ones the pour does reach. Freerouting also necked IMU_SCK to 0.15 mm; moving a via and re-running the jog fixed that. Small GND pads where only one thermal spoke fit got a solid connection instead of a lower spoke rule.
10. **What real schematic error did review find that ERC missed?** Revision A fed an 8.4 V 2S pack into a 5.5 V-max buck. ERC checks connectivity, not ratings. The fix was a wide-input TPS62160 behind a Schottky diode-OR of the battery and USB.
