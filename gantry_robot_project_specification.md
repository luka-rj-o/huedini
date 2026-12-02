# Project Specification: HUE-DINI Autonomous 3-Axis Block-Sorting Gantry Robot

> [!NOTE]
> This specification provides the high-level engineering baseline and the chronological hardware troubleshooting & StallGuard tuning log. For deep subsystem documentation—including full pinouts, serial protocols, OpenCV/ArUco math, 2.5D CAD path planning, the 3D Digital Twin, Xbox teleoperation, and the multi-trial validation suite—see [`README.md`](README.md) and [`docs/`](docs/):
> - [System Architecture & Geometry](docs/architecture.md)
> - [Vision & Eye-in-Hand Kinematics](docs/vision_and_kinematics.md)
> - [State Machine & 2.5D Path Planning](docs/state_machine_and_planning.md)
> - [ESP32 Firmware, I/O & Serial Protocol](docs/esp32_firmware_and_io.md)
> - [Dashboard, 3D Digital Twin & Xbox Teleop](docs/dashboard_and_teleop.md)
> - [Validation Suite, Reports & Bench Tools](docs/validation_and_testing.md)

---

## 1. System Overview

**HUE-DINI** is an autonomous 3-axis Cartesian gantry robot (plus wrist $\theta$ servo and solenoid gripper) designed to locate, weigh, pick, orient, and stack randomly scattered $20 \times 20\text{ mm}$ colored cubes on a fixed course platform.

* **Mechanical Drive (Current V3 Production Tuning):**
  * **X-Axis (`S1`):** NEMA 11 stepper ($1.8^\circ$, $200\text{ steps/rev}$) on a 4-start T8×8 lead screw ($8.0\text{ mm/rev}$ lead), driven by TMC2209 (`0b00`) in StealthChop2 with $8\times$ microstepping + 256× MicroPlyer interpolation ($200.0\text{ steps/mm}$, $350\text{ mA}$ RMS, max $75.0\text{ mm/s}$).
  * **Y-Axis (`S2`):** NEMA 11 stepper on a 20-tooth GT2 belt pulley ($40.0\text{ mm/rev}$), driven by TMC2209 (`0b01`) in StealthChop2 with $8\times$ microstepping + 256× interpolation ($40.0\text{ steps/mm}$, $480\text{ mA}$ RMS / $0.35\times$ hold, max $130.0\text{ mm/s}$).
  * **Z-Axis (`S3`):** NEMA 11 stepper on a 4-start T8×8 lead screw ($8.0\text{ mm/rev}$ lead), driven by TMC2209 (`0b10`) in StealthChop2 with $2\times$ microstepping + 256× interpolation ($50.0\text{ steps/mm}$, $450\text{ mA}$ RMS, max $35.0\text{ mm/s}$).
  * **End-Effector:** MG90S 9g PWM wrist servo ($\theta \in [0^\circ, 90^\circ]$ logical, $+6.0^\circ$ calibrated neutral trim) and a 12V **Normally-Closed (NC)** solenoid gripper switched via relay (`PIN_RELAY = 4`) with dual thermal protection.
* **Course & Fiducial Geometry:**
  * **Inner Playable Course:** $254.0\text{ mm}$ ($10\text{ in}$) $\times 152.4\text{ mm}$ ($6\text{ in}$), elevated $6.35\text{ mm}$ ($1/4\text{ in}$) above the machine base plate, sharing back edge $Y = 0.0\text{ mm}$ with the fiducial border ($X \in [15.0, 269.0]\text{ mm}$, $Y \in [0.0, 152.4]\text{ mm}$).
  * **Outer Fiducial Border:** $284.0 \times 167.4\text{ mm}$ total footprint (origin $(0, 0, 0)$ at bottom-left) with four $15 \times 15\text{ mm}$ `DICT_4X4_50` ArUco markers at `(7.5, 7.5)` (`#0`), `(7.5, 159.9)` (`#1`), `(276.5, 159.9)` (`#2`), and `(276.5, 7.5)` (`#3`).
  * **Motor Travel Strokes (from Homed $0, 0, 0$):** $X = 227.0\text{ mm}$, $Y = 128.0\text{ mm}$, $Z_{\max} = 76.7\text{ mm}$ ($Z=0$ at top home; calibrated course floor descent $Z_{\text{bottom}} = 69.10\text{ mm} = 75.45 - 6.35\text{ mm}$).
  * **Homed Positions (in Fiducial Plate Coordinates):**
    * **Tower Datum:** $(28.5,\; -43.5,\; 127.5)\text{ mm}$.
    * **End-Effector Top:** $(31.7,\; +6.4,\; 97.6)\text{ mm}$.
    * **Camera Optical Center:** $(33.2,\; 48.0,\; 135.4)\text{ mm}$.
  * **Sorting & Laydown Zones (Plate X, Y, Z-up above base plate):**
    * **Red:** $(250.2,\; 115.0,\; 6.35)\text{ mm}$
    * **Green:** $(210.2,\; 115.0,\; 6.35)\text{ mm}$
    * **Blue:** $(170.2,\; 115.0,\; 6.35)\text{ mm}$
    * **Aluminum Pedestal:** $(224.6,\; 44.5,\; 19.3)\text{ mm}$ on a $76.2 \times 76.2\text{ mm}$ ($3'' \times 3''$) raised square platform ($Z_{\text{down}} = 75.45 - 19.3 = 56.15\text{ mm}$).
  * **Block Mass Classes ($20 \times 20\text{ mm}$ cubes):**
    * **Low Infill:** $\le 4.75\text{ g}$ (nominal $\sim 2.46\text{ g}$)
    * **Medium Infill:** $4.75\text{–}8.40\text{ g}$ (nominal $\sim 7.05\text{ g}$)
    * **High Infill:** $8.40\text{–}17.50\text{ g}$ (nominal $\sim 9.75\text{ g}$)
    * **Aluminum:** $> 17.50\text{ g}$ (nominal $\sim 21.6\text{ g}$)
* **Perception (Eye-in-Hand):** UVC USB-A camera ($640 \times 480$) mounted on the moving Y-carriage with calibrated camera-to-gripper offset $(\Delta X = -2.88\text{ mm},\; \Delta Y = -44.36\text{ mm})$ and nominal Z-tilt $(+0.0207,\; +0.0387)\text{ mm/mm}_Z$ (refined live during Phase 2 calibration).
* **Mass & Force Sensing:** HX711 load cell ($629.2\text{ counts/g}$) used for both post-lift mass classification (`TARE`, `WEIGH`) and real-time compressive force-guarded descending (`PRESS` and teleop Z-crash guard).

---

## 2. Three-Tier Distributed Architecture

```text
[ Tier 1: Host PC / Browser ]  <-- (HTTP / WebSockets :8765 over wlan0) -->  [ Tier 2: Raspberry Pi Zero W + MakerSpot 4-Port USB Hub HAT ]  <-- (USB-A to USB-C Serial @ 115200) -->  [ Tier 3: ESP32 + 3x TMC2209 ]
 * 3D WebGL Digital Twin & 2D Map                                             * 6-Phase Autonomous State Machine & 2.5D CAD Planner                                                    * 50 kHz IRAM DDS S-Curve Motion Engine
 * Validation Analytics & 3D Replay                                           * OpenCV 4-Corner ArUco & Perceptual HSV/RGB Vision                                                      * StallGuard4 Sensorless Homing & Crash Detect
 * Optional Browser Gamepad Bridge                                            * Zero-Dep HTTP/WS Server, Reports & Linux evdev Xbox                                                    * HX711 Guarded PRESS, Servo, NC Solenoid, Switches
```

For full architectural, networking (`wlan0` Host mode vs. `usb0` OTG Gadget mode), pinout, protocol, and state-machine specifications, see:
- [`docs/architecture.md`](docs/architecture.md)
- [`docs/esp32_firmware_and_io.md`](docs/esp32_firmware_and_io.md)
- [`docs/vision_and_kinematics.md`](docs/vision_and_kinematics.md)
- [`docs/state_machine_and_planning.md`](docs/state_machine_and_planning.md)
- [`docs/dashboard_and_teleop.md`](docs/dashboard_and_teleop.md)
- [`docs/validation_and_testing.md`](docs/validation_and_testing.md)

---

## 3. Critical Engineering Constraints

1. **Single-Core Pi Zero W Discipline:** Never run continuous `while True` CV loops while the gantry is moving. Autonomous vision uses strict **Stop-and-Capture** framing (capturing only after `OK` from the ESP32), while idle live preview defaults to lightweight **Eco mode** (crosshair + JPEG at ~2.2 FPS without ArUco/HSV overhead).
2. **Graceful Headless & Zero-Client Operation:** `TelemetryServer` uses pure Python stdlib `asyncio` with coalescing delta-frame broadcasts so zero connected clients incur no blocking or serialization overhead.
3. **Full Simulation Mode (`--mock-hardware`):** Both `ESP32SerialBridge` and `VisionPipeline` support deterministic simulation (animated motion, synthetic 4-ArUco + colored-cube OpenCV frames, simulated HX711 weighing/obstacles, and browser gamepad input) so every subsystem can be tested without physical hardware.
4. **Solenoid Thermal Safety:** Because the 12V gripper is Normally Closed (energized only to open), firmware enforces both a 15 s continuous-ON hard cutoff and a 10 s / $0.6\times$ cool-rate leaky-bucket duty-cycle lockout, and automatically de-energizes on E-STOP, sleep, fault, or teleop watchdog expiry.

---

## 4. Hardware Troubleshooting & Issue Resolution Log

### Issue #1: Axis 2 (Y-Axis) TMC2209 Sensorless StallGuard Homing Inconsistency & Premature Trips
* **Date:** November 2026 (subsequently upgraded to $8\times$ StealthChop2 DDS in late Nov / Dec 2026)
* **Component:** Axis 2 (`S2`, Y-Axis, NEMA 11 + TMC2209 over UART, GT2 20T belt drive carrying X+Z gantry bridge).
* **Symptoms:**
  * Axis 2 sensorless homing tripped prematurely mid-travel before reaching the mechanical bumper, or failed to trip upon bumper impact.
  * Manual CLI commands (`s2 500`, `home s2`, `s2 hs...`) caused 15-second timeouts in `serial_bridge.py` due to missing `OK` replies from the ESP32.
  * Physical homing direction was inverted; $+Y$ commands drove the carriage backward into the end stop rather than forward into the course.
* **Root Cause Analysis:**
  1. **Direction Inversion:** Setting `INVERT_DIR_Y = true` (via TMC2209 `shaft()`) and `DEFAULT_HOME_DIR_REVERSE_Y = true` aligned positive motor space ($+Y$) forward into the course and negative steps back toward the $Y = 0$ bumper.
  2. **Insufficient Back-EMF at Low Speed:** Operating at 500 steps/s at $2\times$ generated weak back-EMF. Raising homing speed to $70.0\text{ mm/s}$ ($1.75\text{ rev/s}$) elevated free-motion `SG_RESULT` cleanly above the stall threshold.
  3. **Startup Acceleration Transient & Runway:** Carrying the X+Z carriage on a GT2 belt requires both a pull-away runway (`HOME_BACKOFF_MM_Y = 25.0 mm`) when starting near $Y = 0$ and a blanking window (`HOMING_BLANKING_MS = 350 ms` after `HOMING_RAMP_MS = 250 ms` ramp) plus continuous-HIGH DIAG debounce (`600 us`).
  4. **Interactive CLI Synchronization:** Added `Serial.println("OK");` to all manual CLI handlers in `esp32_firmware.ino`.
* **Current Production Configuration (Axis 2 / Y-Axis — upgraded to $8\times$ StealthChop2 + IRAM DDS):**
  * `SETUP_CURRENT_MA_Y_MOVE = 480` ($480\text{ mA}$ RMS, $0.35\times$ hold $\approx 168\text{ mA}$ standby)
  * `SETUP_MICROSTEPS_Y = 8` ($40.0\text{ steps/mm}$ on 20T GT2 belt pulley, 256× `intpol`)
  * `DEFAULT_HOME_SPEED_Y = 2800.0f` ($70.0\text{ mm/s} = 1.75\text{ rev/s}$ @ $8\times$)
  * `DEFAULT_HOME_SENS_Y = 56` (`SGTHRS = 56`, triggers at $\text{SG\_RESULT} \le 112$; cruise avg ~169, max ~194; premature ceiling `hs=65`)
  * `HOME_BACKOFF_MM_Y = 25.0f`, post-home $1.0\text{ mm}$ pull-off, `SETUP_STALL_SENS_Y = 0` during normal moves to prioritize drift-free travel.

### Issue #2: Axis 1 (X-Axis) and Axis 3 (Z-Axis) Lead Screw Sensorless StallGuard Lag & Failure to Trip
* **Date:** November 2026 (further refined for X $8\times$ microstepping and Z $450\text{ mA}$ vertical torque margin)
* **Component:** Axis 1 (`S1`, X-Axis) and Axis 3 (`S3`, Z-Axis), NEMA 11 + TMC2209, T8×8 lead screws ($8.0\text{ mm/rev}$).
* **Symptoms:**
  * Carriages reached mechanical end stops without tripping StallGuard, grinding against stops until timeout.
  * Initial homing speed ($500\text{ steps/s}$) was too slow and produced weak back-EMF.
* **Root Cause Analysis:**
  1. High mechanical advantage and elastic deflection keep stalled `SG_RESULT` elevated (~56 on X, ~104 on Z lifting against gravity), well above the original `SGTHRS = 20` ($\text{SG\_RESULT} \le 40$) threshold.
  2. Raising homing speed to $16.0\text{ mm/s}$ ($2.0\text{ rev/s} = 120\text{ RPM}$) and matching `SGTHRS` per axis established instant, zero-premature-trip homing.
  3. On Z, adding a $10.0\text{ mm}$ backoff (`HOME_BACKOFF_MM_Z = 10.0`) cleared the $3.8\text{ mm}$ ($350\text{ ms}$) blanking window with $6.2\text{ mm}$ of cruise runway to eliminate top-stop clunk.
* **Current Production Configuration (X & Z Lead Screws):**
  * **X (`S1`):** `SETUP_CURRENT_MA_XZ = 350`, `SETUP_MICROSTEPS_X = 8` ($200.0\text{ steps/mm}$), `DEFAULT_HOME_SPEED_X = 3200.0f` ($16.0\text{ mm/s}$), `DEFAULT_HOME_SENS = 60` ($\le 120$), `SETUP_STALL_SENS_X = 50` ($\le 100$), `HOME_BACKOFF_MM_XZ = 5.0f`.
  * **Z (`S3`):** `SETUP_CURRENT_MA_Z = 450`, `SETUP_MICROSTEPS = 2` ($50.0\text{ steps/mm}$), `DEFAULT_HOME_SPEED_XZ = 800.0f` ($16.0\text{ mm/s}$), `DEFAULT_HOME_SENS_Z = 68` ($\le 136$, premature ceiling `hs=80`), `SETUP_STALL_SENS_Z = 40` ($\le 80$), `HOME_BACKOFF_MM_Z = 10.0f`.

### Issue #3: Lead Screw Pitch vs. Lead Calibration & Jog Distance Discrepancy
* **Date:** November 2026
* **Component:** Axis 1 (`S1`) and Axis 3 (`S3`) T8×8 lead screws.
* **Symptoms:** Jogging $10.0\text{ mm}$ physically moved $\sim 40\text{ mm}$ ($4\times$ overshoot).
* **Root Cause & Resolution:** Conflated $2.0\text{ mm}$ thread pitch with $8.0\text{ mm/rev}$ 4-start lead. Corrected lead calculations (`DEFAULT_STEPS_PER_MM_Z = 50.0` at $2\times$, `DEFAULT_STEPS_PER_MM_X = 200.0` at $8\times$) and added live `STEPS X<f> Y<f> Z<f>` runtime calibration and dashboard presets (`SET_STEPS_CALIBRATION`).

### Issue #4: Idle USB Serial (`cp210x`) URB Stalls & Unsolicited Hardware Events
* **Component:** Pi Zero W ↔ ESP32 USB-UART link (`serial_bridge.py`).
* **Symptoms:** After idle periods on the Pi Zero W's `dwc2` USB host, the Linux `cp210x` driver could stall with `-EPIPE` / stopped URB, causing the next motion or weigh command to time out.
* **Resolution:** Implemented a 25 s idle keepalive `PING` in `esp32-event-monitor`, a two-stage automatic reconnect (Stage 1 soft reopen without DTR/RTS toggle + `PING` to preserve homed stepper position; Stage 2 hard RTS reset + `STEPS`/`SETUP`/`servo offset` restore), and automatic single retry for idempotent commands (`TARE`, `WEIGH`, `SETUP`, `STATUS`, `SLEEP`, `GRIP`, `STEPS`).

### Issue #5: Daylight Cyan Glare, Pedestal Reflections & Camera Z-Tilt
* **Component:** `vision.py` & `kinematics.py`.
* **Symptoms:** Cool daylight glare on the white aluminum pedestal triggered false green/blue detections; bright pedestal reflections merged with cube contours; slight camera boom pitch caused systematic XY offset between $Z_{\text{scan}} = 0$ and block top-face height.
* **Resolution:** Added perceptual RGB excess-channel gates (`R-G`, `G-R`, `G-B`, `B-R`, `B-G`), ROI purity-percentile contour trimming (`_trim_oversized_contour`), 5-frame median ArUco ROI averaging with CLAHE shadow fallback, and live Phase 2 Z-tilt calibration (`calibrate_z_tilt`) at $Z = 40\text{ mm}$ on corner markers `#1` and `#2`.
