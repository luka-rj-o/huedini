[← Back to README](../README.md)

# Web Dashboard, 3D Digital Twin & Xbox Teleoperation

HUE-DINI serves a self-contained Graphite-themed web supervisor directly from the Raspberry Pi Zero W on port `8765`, combining a 60 FPS compiled Onshape 3D WebGL Digital Twin, live telemetry/vision inspection, historical 3D run replay, validation analytics, and Xbox Series X\|S manual control.

**Primary source files:** [`gantry_robot/pi_controller/telemetry_server.py`](../gantry_robot/pi_controller/telemetry_server.py), [`gantry_robot/pi_controller/gamepad.py`](../gantry_robot/pi_controller/gamepad.py), [`gantry_robot/pc_dashboard/`](../gantry_robot/pc_dashboard/), [`gantry_robot/compile_onshape_glb.py`](../gantry_robot/compile_onshape_glb.py), [`gantry_robot/scripts/setup_xbox_bt.sh`](../gantry_robot/scripts/setup_xbox_bt.sh)

---

## 1. Zero-Dependency HTTP, WebSocket & REST Server

[`TelemetryServer`](../gantry_robot/pi_controller/telemetry_server.py) is implemented purely on Python's standard library (`asyncio`, `hashlib`, `struct`, `gzip`)—requiring zero external web frameworks (`FastAPI`/`websockets` not required at runtime).

### Transport & Bandwidth Optimizations
- **Single-Port Dual Protocol (`:8765`):** Serves static dashboard assets and JSON/CSV/JPEG REST endpoints over HTTP/1.1, and upgrades WebSocket connections (`RFC 6455`) on the same port (`ws://<host>:8765/`).
- **Coalescing Delta-Frame Broadcasts:** Rapid state updates coalesce to the latest snapshot (`_pending_state`) without queuing backlog. If `vision_frame_seq` has not incremented since the previous broadcast, `vision_frame_b64` is nulled out on the wire to avoid re-sending identical JPEG payloads over Wi-Fi.
- **Gzip Static Asset Cache:** Caches and gzip-compresses `.bin`, `.js`, `.json`, `.css`, `.html`, `.svg`, `.stl`, and `.glb` assets (notably the compiled 3D CAD mesh) keyed by file mtime.

### HTTP REST API Reference

| Method & Endpoint | Description |
| :--- | :--- |
| `GET /` · `/index.html` · `/app.js` · `/styles.css` · `/assets/*` | Static dashboard UI, vendored Three.js, and compiled Onshape V3 CAD assets |
| `GET /api/state` | Latest full telemetry JSON snapshot |
| `GET /api/reports` | List recent single-run summaries (up to 50) |
| `GET /api/reports/latest` | Full JSON of active or most recent run report |
| `GET /api/reports/<run_id>` | Full JSON report (supports `/download` attachment and `/md` Markdown summary) |
| `DELETE /api/reports/<run_id>` (or `POST .../delete`) | Delete a finished run report (`409 Conflict` if active) |
| `GET /api/validation/suites` | List recent validation suites with KPI summaries |
| `GET /api/validation/suites/<suite_id>` | Full suite JSON (supports `/download`, `/md`, `/csv/trials`, `/csv/cubes`) |
| `DELETE /api/validation/suites/<suite_id>` (or `POST .../delete`) | Delete a completed validation suite (`409 Conflict` if running) |
| `GET /api/validation/suites/<suite_id>/trials/<n>` | Detailed per-trial JSON |
| `GET /api/validation/suites/<suite_id>/trials/<n>/image/<kind>` | Stitched course mosaic JPEG (`before_raw`, `before_annotated`, `after_raw`, `after_annotated`) |
| `POST /api/validation/suites/<suite_id>/trials/<n>/review` | Save human verification verdict (`unreviewed`, `confirmed_accurate`, `discrepancy_found`) and notes |

### WebSocket Protocol (Tier 1 ↔ Tier 2)

**Server → Client Broadcast Keys:** `timestamp`, `state`, `gantry_pose` (`x_mm`, `y_mm`, `z_mm`, `angle_deg`, `grip_closed`), `current_mass_g`, `mass_class`, `load_cell_error`, `load_cell_seq`, `held_block_id`, `steps_per_mm`, `calibration` (mode, detected markers, camera origin, offsets, skew, plate yaw, scale, RMS/max residuals, 2×2 affine `plate_transform`, `kx/ky`, `servo_zero_offset_deg`), `blocks`, `live_fiducials`, `live_blocks`, `live_cv_enabled`, `logs`, `manual_mode`, `validation`, `vision_frame_b64`, `vision_frame_seq`.

**Client → Server Commands (`{"command": "...", ...}`):**
- **Run & Safety:** `START_SCAN`, `PAUSE`, `RESUME`, `RESET`, `EMERGENCY_STOP`, `HOME_ALL`, `FREE_MOTORS`, `WAKE_MOTORS`, `PLAY_CHIME` (`tune`).
- **Jog & Sensors:** `JOG_AXIS` (`axis`, `dist_mm`), `TARE_SCALE`, `WEIGH_BLOCK` / `SAMPLE_MASS`, `RAW_SERIAL` (`line`).
- **Calibration & Camera:** `SET_STEPS_CALIBRATION`, `SET_SERVO_OFFSET` (`delta_deg` or `offset_deg`), `TOGGLE_LIVE_STREAM`, `TOGGLE_LIVE_CV`.
- **Xbox Manual Mode:** `TOGGLE_MANUAL_MODE`, `SET_MODE` (`MANUAL`/`AUTO`), `TELEOP_BROWSER_INPUT`, `SET_GAMEPAD_MAPPING`, `RESET_GAMEPAD_MAPPING`, `MANUAL_TIMER_ACTION`, `BT_RECONNECT`, `BT_PAIR_XBOX`.
- **Validation:** `START_VALIDATION` (`config`), `STOP_VALIDATION`.

---

## 2. 3D WebGL Digital Twin & Dashboard Features

All Three.js libraries (`three.min.js`, `OrbitControls.js`, `GLTFLoader.js`, `STLLoader.js`, `3MFLoader.js`, `fflate.min.js`) are vendored locally under [`gantry_robot/pc_dashboard/assets/vendor/`](../gantry_robot/pc_dashboard/assets/vendor/).

### Compiled Onshape V3 Gantry Assembly
[`compile_onshape_glb.py`](../gantry_robot/compile_onshape_glb.py) compiles an Onshape `V3 Gantry.glb` export into a compact binary WebGL asset (`v3_gantry_compiled.bin` + `v3_gantry_compiled.json`):
- Applies the rigid GLB → Three.js/Plate transform (`threeX = -X_glb`, `threeY = Z_glb`, `threeZ = Y_glb - 16.2`, $\det = +1$).
- Splits 114 occurrence nodes + the `EndEffectorv6Assem` subtree into 5 articulated kinematic stages:
  - **S0 (`world`):** Static base plate, course bed, ArUco border, aluminum pedestal
  - **S1 (`xStage`):** X-slider & Z-tower (translates in `X`)
  - **S2 (`zStage`):** Z-saddle & Y-boom (translates in `X, Z`)
  - **S3 (`yStage`):** Load cell bracket & camera bore (translates in `X, Y, Z`)
  - **S4 (`eeStage` + `plunger`):** Wrist & `EE_V6` gripper jaws (translates in `X, Y, Z`, rotates in `θ`, animates jaw open/close)
- Performs normal-preserving vertex clustering on dense COTS subparts (springs, MGN12H bearings, NEMA 11 internals) and merges 5,271 primitives into ~40–50 draw calls for smooth 60 FPS rendering.

### Supervisor Capabilities
- **Viewport Modes & 6 Camera Presets:** `Split 3D+2D`, `3D CAD`, or `2D Map`; camera presets `Iso`, `Top`, `Front`, `Side`, `Cam POV` (virtual camera inside the physical Load Cell Bracket camera bore with optical reticle), and `Follow EE`.
- **Overlay Toggles & Sandbox:** Toggle `FOV Cone`, `Trail`, `Reach Box`, and `X-Ray CAD` wireframe; preview poses locally with the **4-DOF Sandbox** sliders (`X`, `Y`, `Z↓`, `θ`, `Jaw`) and snap back via `Sync`.
- **Hot-Swap CAD Importer:** Drop any `.3mf`, `.stl`, or `.glb` file in the browser to auto-mate a bulk Onshape assembly into Stages 0–4 or attach a single part to a specific stage.
- **3D Run Replay & Calibration Controls:** Scrub or play back any recorded run report in 3D, tune lead-screw `steps/mm` presets (`T8×8`, `T8×4`, `T8×2`, `Custom`), and nudge wrist servo neutral trim (`-5°`, `-1°`, `+1°`, `+5°`, `Exact`) with persistence to `servo_trim.json`.

---

## 3. Xbox Series X|S Manual Teleoperation

HUE-DINI supports seamless switching between Autonomous CV mode and direct continuous-velocity manual driving via an Xbox Series X\|S controller (Model 1914 BLE or wired USB-C).

```mermaid
flowchart LR
    subgraph Input["Controller Sources (Priority Order)"]
        EV["Pi Linux evdev (BLE HOGP or USB-C) < 2% CPU"]
        BR["Browser W3C Gamepad API Fallback (WS)"]
    end

    subgraph Pi["Tier 2 Pi Zero W (20 Hz _teleop_loop)"]
        MAP["TeleopInputMapper (Deadzone + Curve + Speed Scale + Precision)"]
    end

    subgraph ESP["Tier 3 ESP32 (200 Hz tickTeleopVelocity)"]
        SL["Accel Slew-Rate & Soft-Limit Braking Envelope"]
        ZG["10 Hz HX711 Z-Crash Guard (Default 150 g)"]
        TH["Leaky-Bucket Solenoid Thermal Guard (10 s)"]
        SV["Servo Y>=10 mm Guard + 5 V Power Speed Cap"]
    end

    EV --> MAP
    BR -.-> MAP
    MAP -->|"VEL X Y Z A ZMAX ZG ZF (20 Hz, 350 ms deadman)"| SL
    SL --> ZG
    SL --> TH
    SL --> SV
    SL -->|"POS X Y Z A G ZG DF TH + Haptic Rumble Triggers"| Pi
```

### Entering & Exiting `MANUAL` Mode
- Trigger via **Physical Switch 3 (`LS_3`)**, the dashboard **Xbox Manual Mode** button, or the controller **`MENU`** button.
- If triggered during an autonomous cycle, the state machine cleanly raises `_ManualModeInterrupt`, finishes the active report as `SWITCHED_TO_MANUAL`, and hands control to `MANUAL`.
- If the gantry is not yet homed, entry automatically runs `HOME` + auto-tare so soft limits are guaranteed accurate, then plays the 3-voice `MANUAL_ON` ascending chime (`MANUAL_OFF` descending chime on exit).

### Default Controls (`DEFAULT_GAMEPAD_MAPPING`, Schema v2)

All axes, inversions, button bindings, deadzone (`0.12`), exponential curve (`2.2`), master speed (`65%` default), and precision scale (`25%`) can be remapped live in the interactive SVG **Controller Configuration** modal and persisted to `pi_controller/gamepad_mapping.json`.

| Control | Default Assignment (`bumper_servo` preset) | Additional Built-In Presets |
| :--- | :--- | :--- |
| **X / Y Travel** | Left Stick (`ls_x` / `ls_y`), max `60` / `100 mm/s` | Same across all presets |
| **Z Up / Down** | Right Stick Y (`rs_y`), max `35 mm/s` up / `22 mm/s` guarded down (`30 mm/s` raw) | `triggers_bumpers`: `LT`/`RT` triggers |
| **Wrist Servo ($\theta$)** | Bumpers (`LB`/`RB`), max `92°/s` | `sticks`: Right Stick X (`rs_x`) |
| **Gripper Open** | `A` (Hold-to-open default for thermal safety; optional Toggle mode) | Remappable to any button |
| **Precision Creep** | Hold `LT` (`25%` speed multiplier) | Remappable |
| **Weigh / Home / Soft Halt / Mode** | `X` = Weigh · `Y` = Home All · `B` = Soft Halt · `MENU` = Toggle Auto/Manual | All remappable via interactive `Bind…` |

### Safety Interlocks & Pi Coexistence Features
- **350 ms Deadman Watchdog:** If the Pi stops streaming `VEL` packets for `350 ms` (e.g., Bluetooth drop or disconnect), the ESP32 decelerates all axes to rest and de-energizes the solenoid relay.
- **Soft-Limit Braking Envelope:** Continuously caps velocity to $v \le \sqrt{2 a d_{\text{limit}}}$ toward both `0` and `maxTravelMm` / `ZMAX` so full-stick travel stops smoothly without hitting end stops.
- **HX711 Z-Crash Guard & Haptic Rumble:** Samples the load cell at 10 Hz during downward Z travel; if compressive force exceeds `z_guard_force_g` (default `150 g`), downward Z halts immediately and triggers controller rumble (`strong=0.85`). Lifting Z upward clears the latch immediately.
- **Servo Current-Spike Protection:** While the MG90S servo rotates (with a `120 ms` settle tail), ESP32 caps XY speed to `12 mm/s` and Z speed to `8 mm/s` to avoid 5 V rail droop.
- **Solenoid Thermal Rumble & Latch:** Rumbles warning pulses at `>= 70%` solenoid heat; if the `100%` leaky-bucket thermal limit forces the gripper closed, `TeleopInputMapper` latches grip closed until a fresh button release/press.
- **Telemetry Suspension Mode (`suspended` vs `low_rate` 5 Hz):** Defaults to `suspended` in `MANUAL` mode, pausing periodic WebSocket pose traffic and idle live video so the Pi Zero W's shared 2.4 GHz Wi-Fi/BLE radio maintains minimum Bluetooth input latency.
- **Manual Challenge Stopwatch:** Auto-starts on first joystick motion in `MANUAL` mode and compares human run times and block counts against the latest autonomous cycle baseline (`last_auto_cycle_s`).

### Pi Zero W Bluetooth Pairing
Run [`gantry_robot/scripts/setup_xbox_bt.sh`](../gantry_robot/scripts/setup_xbox_bt.sh) once on the Pi to install `bluez` + `python3-evdev`, add the user to the `input` group, and configure `/etc/bluetooth/main.conf` (`FastConnectable = true`, `Privacy = device`, `JustWorksRepairing = always`). Afterward, controllers can be reconnected or re-paired directly from the dashboard via `XboxBluetoothManager` (`BT_RECONNECT` / `BT_PAIR_XBOX`).

---

[← Previous: ESP32 Firmware & I/O](esp32_firmware_and_io.md) · [Back to README](../README.md) · [Next: Validation & Bench Tools →](validation_and_testing.md)
