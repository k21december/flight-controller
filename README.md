# ESP32-S3 flight controller (new design)

This is a **new design**. It is not a reconstruction, schematic recovery, or record of a previous build. There were no schematics or original sources to recover. The resume bullets below are capability targets the design is aimed at. Nothing in this repository is a measured result from a flight, and no number below was chosen to match an old flight claim.

Targets the design is aimed at:

- A C++ Kalman filter that fuses asynchronous GPS and IMU data into position and attitude, predicting on high-rate IMU samples and correcting when a lower-rate fix arrives.
- Estimation that keeps running through a GPS dropout, with the estimator and a PID loop structured for embedded hardware.
- Noise covariances left as tunable parameters.
- A desktop simulation in the style of a hardware-in-the-loop test: synthetic sensors, the same C++ estimator and controller, and logged outputs.
- A custom KiCad board that carries the flight controller, an IMU, and a GPS module.

## Parts

| Ref | Part | Why this one |
| --- | --- | --- |
| U1 | ESP32-S3-WROOM-1 | The S3 has a single-precision FPU, native USB, and several UARTs, which fits a floating-point Kalman filter better than the RP2040 (Cortex-M0+, no FPU). One MCU keeps the board smaller. A Pico remains a reasonable later split for PIO motor timing. |
| U2 | ICM-42688-P on SPI | Low-noise 6-axis IMU used on current flight-controller boards, with a 1 kHz data register and an interrupt pin. The MPU-6050 is the other common student part; it is older, I2C-only, and often counterfeit, so it was not used. |
| U3 | u-blox NEO-M8N | Common 3.3 V module with UART, NMEA, and UBX. Navigation rate up to 10 Hz is enough for the correction step. The NEO-M9N is a newer drop-in candidate electrically, but this sheet and footprint are the NEO-M8N land pattern. Confirm the pinout before substituting. |
| U4 | TPS62160DGK | 1 A synchronous buck, 3–17 V input, VSSOP-8. The board is specified for a **2S LiPo (6.0–8.4 V)** because a buck-only stage cannot make 3.3 V from a sagging 1S pack. Revision A used a TLV62569, which is rated for 5.5 V input and would have been damaged by 8.4 V. ERC could not catch that; the design review did (`hardware/DESIGN_REVIEW.md`). Feedback is 316 kΩ / 100 kΩ on a 0.8 V reference, 3.33 V. It runs at 100% duty, so USB-only power (about 4.5 V after the diode) still regulates. |
| D1, D2 | SS14 | Schottky diode-OR of the pack and USB VBUS into the buck, so the bench supply and the flight pack can be connected one at a time. |
| J1 | JST PH, 2 pin | Battery input. |
| J2 | USB-C receptacle (USB 2.0, 16 pin) | Native USB on GPIO19/GPIO20 for programming and debug. CC1 and CC2 each have 5.1 kΩ to ground. |
| J3 | U.FL | Active-antenna connector. VCC_RF biases the antenna through 27 nH. |
| J4–J7 | 1×3 pin headers | Motor signal breakout. Pin 1 ground, pin 2 3.3 V, pin 3 PWM. There is no 5 V BEC on this board. |
| J8 | 1×4 header | Debug UART: ground, 3.3 V, TX, RX (GPIO43/GPIO44). |

The IMU footprint is the KiCad IPC land `LGA-14_3x2.5mm_P0.5mm`, which matches the datasheet body (2.5 × 3.0 mm), 0.5 mm pitch, and pin spans (D1 = 1.5 mm, E1 = 1.0 mm). It is not a copy of TDK’s paste stencil. The LGA needs reflow. Pin 1 and the silkscreen arrow must be checked against DS-000347 Figure 16 before assembly. The driver assumes chip +X forward, +Y left, +Z up, and converts that to body forward-right-down.

### GPIO map

| Function | GPIO |
| --- | --- |
| IMU SPI SCK, MOSI, MISO, CS, INT | 12, 11, 13, 10, 9 |
| GPS RX (module TX), GPS TX (module RX), timepulse | 18, 17, 14 |
| Motors 1–4 (front-right, rear-right, rear-left, front-left) | 4, 5, 6, 7 |
| Status LED | 8 |
| USB D−, D+ | 19, 20 |
| Boot (IO0) and reset (EN) | buttons to ground, 10 kΩ pull-ups |

Firmware PWM is scheduled at 400 Hz, 1000–2000 µs. Motors stay off until the debug serial receives `a`. `d` disarms them.

## Architecture

The estimator and the pilot do not include Arduino or ESP-IDF headers. `src/main.cpp` is the only board file. The desktop simulation calls the same `flightStep`.

```mermaid
flowchart LR
  IMU[ICM-42688-P SPI] --> PRED[ESKF predict at the IMU sample]
  GPS[NEO-M8N UART] --> PARSE[NMEA GGA/RMC and UBX NAV-PVT]
  PARSE --> UPD[ESKF position correction when a fix arrives]
  PRED --> EST[Position, velocity, attitude, IMU biases]
  UPD --> EST
  EST --> PID[Position PID, velocity PID, attitude P, rate PID]
  PID --> MIX[X-quad mixer]
  MIX --> ESC[Four PWM outputs]
```

The estimator is one 15-state error-state EKF (`fc::ErrorStateEkf`, `include/fc/ekf.hpp`): the nominal state is NED position, velocity, a body-to-NED quaternion, and accel and gyro biases, and the 15×15 covariance tracks small errors in those. Each IMU sample integrates the bias-corrected IMU through the nominal state and propagates the covariance with F = I + A·dt. Each GPS fix is checked with a chi-square (3 dof) Mahalanobis gate, then applied with a Joseph-form update that is injected into the nominal state and symmetrized. There is no accelerometer tilt measurement: GPS position plus gravity coupling keeps roll and pitch observable, and yaw is only observable while the vehicle accelerates horizontally because there is no magnetometer.

The controller is a cascade. Position PID plus velocity feedforward commands a velocity. Velocity PID commands acceleration. That acceleration, with gravity, sets thrust and a desired attitude. An attitude P term commands body rate. Rate PID commands torque. The mixer maps thrust and torque to four motors. Gains live in `include/fc/config.hpp` and were chosen against the simulation plant below. They are not flight-tuned.

The firmware loop is written to poll the IMU every 1 ms and run the PID every 10 ms. Those are scheduler constants. They were **not** measured on an ESP32-S3.

## Build and run

Desktop tests use CMake and do not need PlatformIO. From the repo root:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/fc_sim --assert
```

`fc_sim` writes `sim/output/metrics.txt` and `sim/output/log.csv`. `--assert` fails the process if the closed-loop checks regress. `--trace` prints a position line twice a second of simulated time.

The ESP32-S3 firmware image, not run in CI:

```bash
pio run -e esp32-s3-devkitc-1
```

`platformio.ini` targets `esp32-s3-devkitc-1` and the Arduino framework. CI (`.github/workflows/ci.yml`) builds the desktop tests only.

KiCad 9.0.9 generated revision A. The generators `hardware/tools/build_hardware.py` and `build_pcb.py` created revision A and are now frozen: **do not re-run them**, because they would overwrite the reviewed edits. From revision A.1 on, the KiCad files are the source of truth and are edited through KiCad or the `kicad-sch`/`kicad-pcb` MCP tools.

Check the schematic (exits non-zero on any ERC error):

```bash
bash hardware/check_erc.sh
```

The project libraries are `hardware/kicad/sym-lib-table` and `fp-lib-table`. ERC needs those tables so the embedded symbols resolve.

## Simulation

All figures in this section are **desktop simulation results** from one deterministic run of `./build/fc_sim --assert` on this machine. They are not flight results.

Setup:

- 60 s, closed loop. The plant is a 0.60 kg rigid quad, motor offset 0.09 m from center, diagonal inertia 0.0045 / 0.0045 / 0.008 kg·m², first-order motor lag 15 ms, and linear velocity drag 0.20 s⁻¹. Thrust is linear in the motor command. None of those coefficients were measured on an airframe.
- Simulated time steps: plant 1 kHz, IMU 200 Hz, control 100 Hz, GPS 5 Hz. The 100 Hz figure is the simulated control period, not a rate measured on a chip.
- IMU noise: accel standard deviation 0.05 m/s², gyro 0.002 rad/s, plus constant biases (0.03, −0.02, 0.04) m/s² and (0.0005, −0.0004, 0.001) rad/s.
- GPS noise: 1.2 m horizontal, 2.5 m vertical. One injected 100 m north outlier at t = 10 s. GPS is removed from t = 20 s to t = 35 s.
- The local origin used to build NMEA is 42.3398 N, 71.0892 W, 20 m. That is only a coordinate origin for the synthetic sentences. It is not a flight location.
- The vehicle starts in hover at 8 m above that origin and is asked to fly a slow horizontal path, then hold. The Kalman filter’s origin is the first GPS fix, so the pilot flies in that frame.
- Filter noise densities, initial sigmas and the gate are the values in `EkfConfig` (`include/fc/config.hpp`), set against this noise model with the reason for each in a comment. They have not been tuned on a flight.

Measured on that run. **These figures are from the old linear filter and are stale.** After the ESKF replaced it, `fc_sim` reports a max dropout error of about 4.4 m and a fused RMS at GPS epochs of about 0.96 m. Phase 5 regenerates this table.

| Metric | Value |
| --- | --- |
| Kalman `predict` throughput | 8,139,858 calls/s |
| Attitude update + predict throughput | 3,915,800 calls/s |
| Wall time for the 60 s scenario | 0.044 s |
| RMS position error, fused estimate vs truth, at GPS epochs | 1.316 m |
| RMS position error, raw GPS vs truth, same epochs, outlier excluded | 3.124 m |
| RMS position error of the fused estimate during the 15 s dropout | 7.338 m |
| Max position error of the fused estimate during the dropout | 15.749 m |
| RMS position tracking error, truth vs the waypoint, whole run | 6.249 m |
| RMS tracking error before the dropout (t < 20 s) | 1.393 m |
| RMS tracking error during the dropout | 6.951 m |
| Minimum altitude in the run | 6.167 m |
| GPS updates accepted / rejected | 223 / 1 |
| Injected outliers rejected | 1 |

The throughput numbers are one wall-clock sample of the C++ filter on this desktop. They are not an embedded loop rate, and they move if the machine is busy. The position errors come from a fixed random seed and the plant above; they repeated exactly across reruns. The fused estimate beat raw GPS at the GPS sample times (1.316 m vs 3.124 m). During the dropout the estimate coasted, the vehicle climbed and slid while the filter lagged the accel bias, and altitude stayed above 6 m. After GPS returned, the track came back toward the waypoint. The single 100 m outlier was rejected and did not move the state.

No 50 Hz claim is made. Nothing in this repo was timed on an ESP32 or a Pico.

## KiCad

Tool: KiCad 9.0.9 (`kicad-cli`).

Schematic ERC (`kicad-cli sch erc --severity-all`), report `hardware/kicad/erc.rpt`, after the revision A.1 design review:

```
** ERC messages: 0  Errors 0  Warnings 0
```

Revision A was also ERC-clean but had a real error (a 5.5 V buck on a 2S pack) plus two datasheet-level issues (NEO-M8N VDD_USB, IMU decoupling). `hardware/DESIGN_REVIEW.md` lists every check with netlist evidence, the fixes, and the items left for a human decision. The BOM with MPNs is `hardware/out/bom.csv`, and every MPN is tagged `VERIFY` until it has been checked against a datasheet.

PCB DRC (`kicad-cli pcb drc --severity-all`) on the placed and partially routed board, report `hardware/kicad/drc.rpt`:

```
** Found 205 DRC violations **
** Found 74 unconnected pads **
** Found 0 Footprint errors **
```

Violation counts in that report: 122 dangling tracks, 74 unconnected items, 27 clearance, 24 co-located holes, 12 solder-mask bridges, 10 shorts, 3 items-not-allowed, 2 track crossings, 2 silkscreen edge clearance, 1 copper edge clearance, 1 courtyard overlap, 1 dangling via.

The board is an 84 × 124 mm, 2-layer placement: ESP32-S3 module with the antenna keepout toward the board edge, IMU and GPS on the opposite side, buck and USB-C, four motor headers, and a bottom-side ground zone. The router did **not** produce a fabrication-clean layout. Treat the DRC report as the status of this revision, not as a board ready to order.

Renders:

- `hardware/kicad/renders/schematic.pdf`
- `hardware/kicad/renders/flight-controller.svg`
- `hardware/kicad/renders/pcb-top.svg`
- `hardware/kicad/renders/pcb-top.png` (KiCad 3D render; STEP models for the modules were not installed, so the modules show as their pads)

## Limitations

- No board has been fabricated, assembled, or flashed. No GPIO, SPI, UART, PWM, or loop rate has been measured on hardware.
- There are no flight logs. Covariances and PID gains are simulation parameters.
- DRC is not clean. See the counts above.
- The NEO-M8N RF path is a schematic bias network, not a measured 50 Ω antenna match.
- The IMU land is an IPC pattern checked against the datasheet outline, not a vendor stencil.
- At rest, horizontal accelerometer bias and roll/pitch error look the same to GPS, so the filter only separates them once the vehicle manoeuvres. Gyro z bias is poorly observable for the same reason.
- Yaw has no magnetometer or GPS-course aiding.
- The plant ignores propeller aerodynamics and treats motor thrust as linear in command.
