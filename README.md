<div align="center">
  <img src="gantry_robot/pc_dashboard/logo.png" alt="HUE-DINI Logo" width="140" />
  <h1>HUE-DINI</h1>
  <p><strong>Autonomous 3-Axis Cartesian Block-Sorting Gantry Robot (ME 380)</strong></p>
  <p>
    Classical OpenCV Eye-in-Hand Vision &middot; 2.5D CAD-Safe Path Planning &middot; HX711 Force-Guarded Weighing<br/>
    ESP32 50 kHz DDS S-Curve Motion &middot; Live 3D WebGL Digital Twin &middot; Xbox Series X|S Teleoperation
  </p>
</div>

---

**HUE-DINI** is a three-tier autonomous Cartesian gantry robot built for ME 380. Using a downward-facing eye-in-hand UVC camera, a 4-corner ArUco ground-truth calibration routine, perceptual HSV/RGB color segmentation, a 2.5D CAD-envelope path planner, and an HX711 load-cell-instrumented normally-closed solenoid gripper, HUE-DINI locates randomly scattered $20 \times 20\text{ mm}$ colored cubes, weighs each cube mid-lift, routes heavy aluminum cubes to an elevated pedestal, and sorts plastic cubes into color-coded stacks.

## Documentation Map

Detailed engineering references are organized by subsystem in [`docs/`](docs/):

| Guide | What It Covers | Primary Code |
| :--- | :--- | :--- |
| [**System Architecture & Geometry**](docs/architecture.md) | 3-tier hardware topology, Pi Zero W USB host vs. gadget networking, CAD datums, coordinate frames, workspace limits, mass bins, and stack zones | [`config.py`](gantry_robot/pi_controller/config.py) |
| [**Vision & Eye-in-Hand Kinematics**](docs/vision_and_kinematics.md) | Stop-and-Capture V4L2 pipeline, 4-corner ArUco Procrustes/affine & live Z-tilt calibration, perceptual HSV/RGB gates, contour purity trimming, and pixel-to-plate math | [`vision.py`](gantry_robot/pi_controller/vision.py), [`kinematics.py`](gantry_robot/pi_controller/kinematics.py) |
| [**State Machine & 2.5D Path Planning**](docs/state_machine_and_planning.md) | Complete state lifecycle, 6-phase autonomous workflow, CAD-envelope beam-search planner, 3rd-blue-last pedestal rule, temporary staging, and force-spike recovery | [`state_machine.py`](gantry_robot/pi_controller/state_machine.py), [`kinematics.py`](gantry_robot/pi_controller/kinematics.py) |
| [**ESP32 Firmware, I/O & Serial Protocol**](docs/esp32_firmware_and_io.md) | GPIO pinout, TMC2209 UART tuning, 50 kHz IRAM DDS S-curve ISR, StallGuard4 sensorless homing, HX711 guarded `PRESS`, solenoid thermal protection, chimes, and ASCII protocol | [`esp32_firmware.ino`](gantry_robot/esp32_firmware/esp32_firmware.ino), [`serial_bridge.py`](gantry_robot/pi_controller/serial_bridge.py) |
| [**Dashboard, 3D Digital Twin & Xbox Teleop**](docs/dashboard_and_teleop.md) | Zero-dependency HTTP/WebSocket telemetry server, compiled Onshape Three.js digital twin, 3D run replay, REST API, and Xbox Series X\|S continuous velocity teleoperation | [`telemetry_server.py`](gantry_robot/pi_controller/telemetry_server.py), [`gamepad.py`](gantry_robot/pi_controller/gamepad.py), [`pc_dashboard/`](gantry_robot/pc_dashboard/) |
| [**Validation Suite, Reports & Bench Tools**](docs/validation_and_testing.md) | Automated multi-trial sort/verify/de-sort validation, streaming Voronoi orthomosaic stitcher, accuracy & timing analytics, run reports, and hardware test scripts | [`validation.py`](gantry_robot/pi_controller/validation.py), [`report_logger.py`](gantry_robot/pi_controller/report_logger.py) |
| [**Project Specification & Tuning Log**](gantry_robot_project_specification.md) | Master system specification summary and chronological hardware troubleshooting / StallGuard tuning log | [`HUE-DINI-NOV3.pdf`](HUE-DINI-NOV3.pdf) |

---

## System Architecture at a Glance

```mermaid
flowchart LR
    subgraph T1["Tier 1: Host PC / Browser"]
        UI["3D WebGL Digital Twin + 2D Map"]
        VAL["Validation Analytics & Run Replay"]
        BGP["Optional Browser Gamepad API"]
    end

    subgraph T2["Tier 2: Raspberry Pi Zero W + MakerSpot USB Hub HAT"]
        FSM["State Machine & 2.5D CAD Planner"]
        CV["OpenCV ArUco + Perceptual HSV Vision"]
        WS["Zero-Dep HTTP / RFC 6455 WebSocket Server :8765"]
        SER["ESP32 Serial Bridge (Auto-Recovery)"]
        GP["Linux evdev Xbox Controller & BlueZ"]
    end

    subgraph T3["Tier 3: ESP32 Real-Time Controller"]
        DDS["50 kHz IRAM DDS S-Curve Engine"]
        TMC["3x TMC2209 UART (X, Y, Z) + StallGuard4"]
        IO["HX711 Load Cell · MG90S Servo · NC Solenoid"]
        SW["Hardware Switches: Start · E-Stop · Mode"]
    end

    UI <-->|"HTTP / WS JSON (Wi-Fi wlan0)"| WS
    VAL <-->|"REST API /api/*"| WS
    BGP -.->|"TELEOP_BROWSER_INPUT"| WS
    WS <--> FSM
    CV <--> FSM
    GP <--> FSM
    FSM <--> SER
    SER <-->|"USB Serial 115200 baud (ASCII)"| DDS
    DDS --- TMC
    DDS --- IO
    SW --> DDS
```

### Core Capabilities

- **Zero-NN Classical Computer Vision:** Runs comfortably on a single-core Raspberry Pi Zero W (`armv6l`, 512 MB RAM) using strict **Stop-and-Capture** V4L2 framing, 4-corner `DICT_4X4_50` ArUco Procrustes/affine plate registration, live camera Z-tilt calibration, perceptual HSV + excess-RGB glare gating, and contour purity trimming.
- **2.5D CAD-Envelope Shortest-Path Planner:** Evaluates moving Onshape V3 stage clearance envelopes (`zStage` Y-boom/rail, `yStage` clamp/camera arm, `eeStage` body, and directional solenoid OBB) inside a beam search (`width = 24`) to minimize XY + weighted Z travel while preventing stack collisions, automatically enforcing the 3rd-blue-last pedestal rule and temporary staging when zones are obstructed.
- **Force-Guarded Picking, Weighing & Stacking:** Deterministic 50 kHz hardware-timer DDS S-curve motion on ESP32 paired with continuous HX711 compressive force guarding (`PRESS`), symmetric pre-tare/weigh conditioning dips, 2–3 sample trimmed weighing, and automatic misalignment retry recovery (up to 3 retries on pick/drop).
- **Live 3D CAD Digital Twin & Run Replay:** Browser dashboard served directly from the Pi with zero external Python web dependencies (`pc_dashboard/`), featuring a compiled 5-stage Onshape V3 WebGL assembly, 6 camera presets (`Iso`, `Top`, `Front`, `Side`, `Cam POV`, `Follow EE`), 4-DOF kinematic sandbox, `.3mf`/`.stl`/`.glb` hot-swap importer, and historical 3D run replay.
- **Xbox Series X\|S Manual Mode:** Seamless mode switching via physical panel switch, dashboard, or controller `MENU` button; 20 Hz Pi input streamed to a 200 Hz ESP32 slew-rate velocity engine with soft-limit braking, 10 Hz HX711 Z-crash guard, leaky-bucket solenoid thermal protection, haptic rumble, and a head-to-head challenge stopwatch.
- **Automated Multi-Trial Validation Suite:** Unattended `Sort -> Final Verification Scan -> Recovery -> Random De-Sort` loops that stitch ~1.2 MB Voronoi course orthomosaics before and after each trial and compute detection accuracy, aluminum confusion matrices, placement timing distributions, and 14×9 spatial error heatmaps.

---

## Key Hardware & Kinematic Specifications

| Parameter | Current Production Value | Source |
| :--- | :--- | :--- |
| **X-Axis (`S1`)** | NEMA 11 + TMC2209 (`0b00`), T8×8 lead screw ($8\text{ mm/rev}$), $8\times$ microstep ($200.0\text{ steps/mm}$), $350\text{ mA}$ RMS, stroke $227.0\text{ mm}$, max $75\text{ mm/s}$ | [`esp32_firmware.ino`](gantry_robot/esp32_firmware/esp32_firmware.ino#L80-L120) |
| **Y-Axis (`S2`)** | NEMA 11 + TMC2209 (`0b01`), 20T GT2 belt ($40\text{ mm/rev}$), $8\times$ microstep ($40.0\text{ steps/mm}$), $480\text{ mA}$ RMS ($0.35\times$ hold), stroke $128.0\text{ mm}$, max $130\text{ mm/s}$ | [`esp32_firmware.ino`](gantry_robot/esp32_firmware/esp32_firmware.ino#L80-L120) |
| **Z-Axis (`S3`)** | NEMA 11 + TMC2209 (`0b10`), T8×8 lead screw ($8\text{ mm/rev}$), $2\times$ microstep ($50.0\text{ steps/mm}$), $450\text{ mA}$ RMS, max stroke $76.7\text{ mm}$ ($69.10\text{ mm}$ to course floor), max $35\text{ mm/s}$ | [`esp32_firmware.ino`](gantry_robot/esp32_firmware/esp32_firmware.ino#L80-L120) |
| **End-Effector** | MG90S PWM wrist servo ($0\text{–}90^\circ$ logical, $+6.0^\circ$ neutral trim), 12V **Normally-Closed** solenoid gripper via relay (15 s hard + 10 s leaky-bucket thermal guards), HX711 load cell ($629.2\text{ counts/g}$) | [`config.py`](gantry_robot/pi_controller/config.py#L144-L147), [`esp32_firmware.ino`](gantry_robot/esp32_firmware/esp32_firmware.ino#L137-L162) |
| **Playable Course & Fiducials** | $254.0 \times 152.4\text{ mm}$ playable bed ($X \in [15, 269]$, $Y \in [0, 152.4]$, elevated $6.35\text{ mm}$) inside a $284.0 \times 167.4\text{ mm}$ border with 4 corner $15 \times 15\text{ mm}$ ArUco markers (`IDs 0–3`) | [`config.py`](gantry_robot/pi_controller/config.py#L84-L93) |
| **Camera-to-Gripper Offset** | $\Delta X = -2.88\text{ mm}$, $\Delta Y = -44.36\text{ mm}$; nominal Z-tilt $(+0.0207, +0.0387)\text{ mm/mm}_Z$ (refined live in Phase 2) | [`config.py`](gantry_robot/pi_controller/config.py#L177-L180) |
| **Sorting Zones (Plate XYZ)** | Red `(250.2, 115.0, 6.35)`, Green `(210.2, 115.0, 6.35)`, Blue `(170.2, 115.0, 6.35)`, Aluminum Pedestal `(224.6, 44.5, 19.3)` ($76.2 \times 76.2\text{ mm}$ raised platform) | [`config.py`](gantry_robot/pi_controller/config.py#L234-L244) |
| **Mass Classes ($20\text{ mm}$ cubes)** | Low Infill $\le 4.75\text{ g}$ ($\sim 2.46\text{ g}$), Med Infill $\le 8.40\text{ g}$ ($\sim 7.05\text{ g}$), High Infill $\le 17.50\text{ g}$ ($\sim 9.75\text{ g}$), Aluminum $> 17.50\text{ g}$ ($\sim 21.6\text{ g}$) | [`config.py`](gantry_robot/pi_controller/config.py#L106-L113) |

---

## Quick Start

### 1. Laptop Simulation Mode (No Hardware Required)

Test the complete OpenCV pipeline, 4-corner synthetic ArUco calibration, 2.5D path planner, 3D WebGL Digital Twin, validation suite, and browser gamepad teleop on any Windows/macOS/Linux machine:

```bash
cd gantry_robot
pip install -r requirements.txt
python -m pi_controller.main --mock-hardware
```

Open **`http://localhost:8765/`** in a browser. Pass `--auto-start` to launch a full simulated sort cycle automatically, or use the interactive `huedini>` CLI REPL (`start`, `pause`, `home`, `status`, `blocks`, `chime`, `raw <cmd>`).

### 2. Raspberry Pi Zero W Hardware Deployment

Ensure the Pi Zero W USB controller is configured for Host mode (`dtoverlay=dwc2,dr_mode=host`) so the MakerSpot 4-Port USB Hub HAT enumerates the UVC camera (`/dev/video0`) and ESP32 (`/dev/ttyUSB0`):

```bash
cd gantry_robot
python3 -m pi_controller.main --port /dev/ttyUSB0 --camera-index 0 --ws-host 0.0.0.0 --ws-port 8765
```

Then connect from any laptop on the same Wi-Fi network at **`http://<pi-ip>:8765/`**.

> [!TIP]
> To pair an Xbox Series X\|S wireless controller over Bluetooth BLE directly to the Pi Zero W, run [`gantry_robot/scripts/setup_xbox_bt.sh`](gantry_robot/scripts/setup_xbox_bt.sh) or use the **Pair / Re-Pair** button inside the dashboard's **Xbox Manual** tab.

### 3. Flashing ESP32 Firmware (PlatformIO)

```bash
cd gantry_robot/esp32_firmware
pio run -t upload
```

Build configuration and library pins (`AccelStepper`, `TMCStepper`, `ESP32Servo`, `HX711`, `-O2` optimization) are defined in [`platformio.ini`](gantry_robot/esp32_firmware/platformio.ini). Windows CP2102/CP210x USB-UART drivers are bundled under [`cp2102_driver/`](cp2102_driver/) and [`cp210x_win11_driver/`](cp210x_win11_driver/).

---

## Repository Structure

```text
.
├── README.md                              # Project overview & documentation hub (this file)
├── gantry_robot_project_specification.md  # System specification & hardware tuning log
├── HUE-DINI-NOV3.pdf                      # Electrical schematic (ESP32, 3x TMC2209, HX711, relay, switches)
├── HUE-DINI-NOV3.txt                      # Original baseline bench-test Arduino sketch
├── docs/                                  # Modular subsystem documentation
│   ├── architecture.md                    # 3-tier architecture, networking, CAD frames & specs
│   ├── vision_and_kinematics.md           # ArUco calibration, HSV/RGB CV pipeline & transforms
│   ├── state_machine_and_planning.md      # 6-phase FSM, 2.5D CAD beam-search planner & recovery
│   ├── esp32_firmware_and_io.md           # Pinouts, DDS S-curve ISR, StallGuard4, HX711 & serial protocol
│   ├── dashboard_and_teleop.md            # WebSocket/REST server, 3D Digital Twin & Xbox teleop
│   └── validation_and_testing.md          # Multi-trial validation, orthomosaic stitching & test scripts
├── gantry_robot/
│   ├── requirements.txt                   # Python dependencies (opencv-contrib, numpy, pyserial, evdev)
│   ├── esp32_firmware/
│   │   ├── esp32_firmware.ino             # Tier 3 real-time motion, I/O, teleop & chime firmware
│   │   └── platformio.ini                 # PlatformIO build config (esp32dev, -O2)
│   ├── pi_controller/
│   │   ├── main.py                        # CLI entry point & interactive REPL
│   │   ├── config.py                      # Calibrated geometry, HSV gates, mass bins & motion defaults
│   │   ├── state_machine.py               # 6-phase autonomous FSM, validation runner & teleop loop
│   │   ├── vision.py                      # V4L2 Stop-and-Capture, ArUco, HSV/RGB CV & mock renderer
│   │   ├── kinematics.py                  # Procrustes/affine calibration, Z-tilt & 2.5D CAD planner
│   │   ├── serial_bridge.py               # Deterministic ASCII serial master with URB auto-recovery
│   │   ├── telemetry_server.py            # Zero-dependency HTTP + RFC 6455 WebSocket + REST server
│   │   ├── gamepad.py                     # Linux evdev Xbox reader, input mapper & BlueZ manager
│   │   ├── validation.py                  # Validation analytics, DeSortPlanner & Voronoi stitcher
│   │   └── report_logger.py               # Single-run JSON + Markdown diagnostic recorder
│   ├── pc_dashboard/                      # Graphite-themed 3D Digital Twin & supervisor web UI
│   │   ├── index.html, app.js, styles.css # WebGL Three.js twin, 2D map, replay, validation & Xbox UI
│   │   └── assets/                        # Compiled Onshape V3 Gantry (.bin/.json) & vendored Three.js
│   ├── scripts/setup_xbox_bt.sh           # Pi Zero W BlueZ BLE HOGP & evdev setup helper
│   ├── reports/                           # Saved diagnostic run reports (.json & .md)
│   ├── compile_onshape_glb.py             # Onshape V3 Gantry GLB -> WebGL stage compiler
│   ├── integration_test_hardware.py       # End-to-end Pi -> ESP32 + camera hardware bench suite
│   ├── integration_test_system.py         # Zero-dependency WebSocket & telemetry integration test
│   └── test_axis.py, sweep_homing.py, stress_test_s2.py, sleep_motors.py
├── img cache/                             # Printable 15x15 mm ArUco corner markers (IDs 0–3)
├── sd_boot_backup/                        # Raspberry Pi OS boot config backup (cmdline, config, cloud-init)
└── cp2102_driver/, cp210x_win11_driver/   # Silicon Labs CP210x Windows USB-UART drivers
```
