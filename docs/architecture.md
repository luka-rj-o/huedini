[← Back to README](../README.md)

# System Architecture, Hardware & Geometry

This guide documents HUE-DINI's three-tier distributed hardware/software architecture, Raspberry Pi Zero W networking constraints, physical coordinate frames, calibrated CAD datums, and sorting course geometry.

**Primary source files:** [`gantry_robot/pi_controller/config.py`](../gantry_robot/pi_controller/config.py), [`gantry_robot/pi_controller/main.py`](../gantry_robot/pi_controller/main.py), [`HUE-DINI-NOV3.pdf`](../HUE-DINI-NOV3.pdf)

---

## 1. Three-Tier Distributed Architecture

HUE-DINI separates visualization, perception/orchestration, and real-time step generation across three decoupled compute tiers so that network jitter or browser disconnects never disturb stepper timing or vision accuracy.

```mermaid
flowchart TB
    subgraph T1["Tier 1 — Supervisor PC / Browser (Optional)"]
        A1["Graphite 3D WebGL Digital Twin (Three.js)"]
        A2["2D Tactical Map · Run Replay · Validation UI"]
        A3["Optional Browser Gamepad API Bridge"]
    end

    subgraph T2["Tier 2 — Raspberry Pi Zero W + MakerSpot 4-Port USB Hub HAT"]
        B1["GantryStateMachine (6-Phase Autonomous + Validation + Teleop)"]
        B2["VisionPipeline (OpenCV ArUco + Perceptual HSV/RGB)"]
        B3["EyeInHandKinematics & WorldCatalogAndPlanner (2.5D CAD Beam Search)"]
        B4["TelemetryServer (Zero-Dep HTTP + RFC 6455 WebSocket + REST :8765)"]
        B5["ESP32SerialBridge (115200 ASCII Master + URB Auto-Recovery)"]
        B6["XboxGamepadReader (Linux evdev BLE/USB) & BlueZ Manager"]
    end

    subgraph T3["Tier 3 — ESP32 DevKit + Custom Carrier Board"]
        C1["50 kHz IRAM Hardware Timer DDS S-Curve Engine"]
        C2["3x TMC2209 Drivers on Shared UART (StallGuard4 + StealthChop2)"]
        C3["HX711 Load Cell Amplifier (629.2 counts/g)"]
        C4["MG90S Wrist Servo + 12V NC Solenoid Gripper Relay"]
        C5["Hardware Panel Switches (Start · E-Stop · Auto/Manual Mode)"]
    end

    T1 <-->|"HTTP / WS JSON (Wi-Fi wlan0)"| B4
    B4 <--> B1
    B2 <--> B1
    B3 <--> B1
    B6 <--> B1
    B1 <--> B5
    B5 <-->|"USB-A to USB-C Serial (/dev/ttyUSB0)"| C1
    C1 --- C2
    C1 --- C3
    C1 --- C4
    C5 --> C1
```

### Tier 1 — Host PC / Browser (Optional Visualizer & Controller)
- Served directly from the Pi at `http://<pi-ip>:8765/` with all Three.js dependencies vendored locally (`gantry_robot/pc_dashboard/assets/vendor/`) for offline LAN use.
- Completely optional: the Pi Zero W runs autonomously headless, and browsers can connect or disconnect mid-cycle without affecting the state machine.

### Tier 2 — Raspberry Pi Zero W Rev 1.1 (`armv6l`, 512 MB RAM)
- Runs headless Raspberry Pi OS Lite (Kernel 6.18) with a **MakerSpot 4-Port Stackable USB Hub HAT** mated underneath via 4 pogo pins (`+5V`, `GND`, `D+`, `D-`).
- Drives the UVC USB camera (`/dev/video0` via V4L2) and ESP32 USB-UART bridge (`/dev/ttyUSB0` via `cp210x`) through the MakerSpot hub, plus optional Bluetooth BLE or wired USB-C Xbox Series X\|S controllers via Linux `evdev`.

> [!IMPORTANT]
> **USB Host vs. USB OTG Gadget Mutual Exclusion on Pi Zero W:**
> The Pi Zero W has only a single `dwc2` USB data bus shared between the Micro-USB data port and the MakerSpot HAT pogo pins:
> - **Production Run Mode (`dtoverlay=dwc2,dr_mode=host`):** MakerSpot 4-port USB Hub is active (camera + ESP32 connected); PC connects wirelessly over onboard 2.4 GHz Wi-Fi (`wlan0`).
> - **Provisioning / Direct Tether Mode (`dtoverlay=dwc2,dr_mode=peripheral`):** Single Micro-USB cable provides `g_ncm` USB Ethernet (`usb0`, hostname `huedini`, static IPs `169.254.100.2/16` / `192.168.137.2/24`). Reference boot configuration files are backed up in [`sd_boot_backup/`](../sd_boot_backup/).

### Tier 3 — ESP32 + 3× TMC2209 Real-Time Motion & I/O Controller
- Deterministic C++ firmware built with PlatformIO (`-O2`, see [`esp32_firmware/platformio.ini`](../gantry_robot/esp32_firmware/platformio.ini)).
- Owns all hard real-time operations: 50 kHz IRAM step pulse generation, StallGuard4 sensorless homing & crash detection, HX711 compressive force-guarded pressing (`PRESS`), 200 Hz velocity teleoperation (`VEL`), solenoid thermal watchdogs, debounced physical switches, and stepper audio chimes.

---

## 2. Coordinate Frames & CAD Datums

HUE-DINI maintains three explicit coordinate frames across [`config.py`](../gantry_robot/pi_controller/config.py) and [`kinematics.py`](../gantry_robot/pi_controller/kinematics.py):

| Frame | Axes & Units | Origin & Sign Convention |
| :--- | :--- | :--- |
| **Motor Travel Space** | `(motor_x, motor_y, motor_z_down)` in mm | `(0, 0, 0)` at homed mechanical stops. `+X` moves right ($0\text{–}227.0\text{ mm}$), `+Y` moves forward into course ($0\text{–}128.0\text{ mm}$), `+Z_down` moves **downward** from top home ($0\text{–}69.10\text{ mm}$ floor / $76.7\text{ mm}$ max stroke). |
| **Fiducial Plate Space** | `(plate_x, plate_y, plate_z_up)` in mm | `(0, 0, 0)` at bottom-left corner of the $284.0 \times 167.4\text{ mm}$ outer fiducial border, with `plate_z_up = 0` at the machine base plate. Course surface sits at `plate_z_up = 6.35 mm` ($1/4''$). |
| **Camera Image Space** | `(u_px, v_px)` in pixels ($640 \times 480$) | Optical center at `(320, 240)`. Image `+u` maps to physical **`-X`**; image `+v` maps to physical **`+Y`** (rotated by calibrated camera skew). |

### Nominal Homed Positions (at Motor `X = 0, Y = 0, Z_down = 0`)

| Assembly Reference | Plate X (mm) | Plate Y (mm) | Plate Z-up (mm) | Offset from Tower Datum (mm) |
| :--- | ---: | ---: | ---: | :--- |
| **Tower Datum Origin** | `28.5` | `-43.5` | `127.5` | `(0.0, 0.0, 0.0)` |
| **End-Effector Top** | `31.7` | `+6.4` | `97.6` | `(+3.2, +49.9, -29.9)` |
| **Camera Optical Center** | `33.2` | `48.0` | `135.4` | `(+4.7, +91.5, +7.9)` |

### Calibrated Camera-to-Gripper Rigidity & Z-Tilt

Because the camera and gripper are rigidly mounted on the Y-carriage (`yStage`), once the camera is placed over a plate target $(X, Y)$, the gripper reaches the exact same plate target by subtracting the motor-frame camera-to-gripper offset:

$$X_{\text{grip,motor}} = X_{\text{cam,motor}} - \Delta X_{\text{offset}}, \qquad Y_{\text{grip,motor}} = Y_{\text{cam,motor}} - \Delta Y_{\text{offset}}$$

| Calibration Parameter | Nominal Value (`config.py`) | Notes |
| :--- | :--- | :--- |
| `camera_to_gripper_offset_x_mm` | **`-2.88 mm`** | Refined empirically for laydown symmetry and Z-tilt |
| `camera_to_gripper_offset_y_mm` | **`-44.36 mm`** | Camera sits forward (`+Y`) of the gripper jaws |
| `cam_tilt_x_mm_per_mm_z` | **`+0.0207 mm/mmZ`** | Refined live during Phase 2 Z-tilt check at $Z = 40\text{ mm}$ |
| `cam_tilt_y_mm_per_mm_z` | **`+0.0387 mm/mmZ`** | Shifts effective XY offsets if boom pitch changes |
| `servo_zero_offset_deg` | **`+6.0°`** | Persisted in `pi_controller/servo_trim.json`, synced to ESP32 on connect/home |

---

## 3. Course Layout, Fiducials & Sorting Zones

```text
Plate Y (mm)
167.4 ┌──────────────────────────────────────────────────────────┐
      │ [A1 (7.5,159.9)]                        [A2 (276.5,159.9)]│
152.4 │   ┌──────────────────────────────────────────────────┐   │
      │   │  PLAYABLE COURSE: 254.0 x 152.4 mm (Z = +6.35)   │   │
115.0 │   │                       [BLUE]   [GREEN]   [RED]   │   │
      │   │                      (170.2)   (210.2)  (250.2)  │   │
      │   │                                                  │   │
 44.5 │   │                                 ┌─────────────┐  │   │
      │   │                                 │  ALUMINUM   │  │   │
      │   │                                 │  PEDESTAL   │  │   │
      │   │                                 │ 76.2x76.2mm │  │   │
      │   │                                 │(224.6, 44.5)│  │   │
      │   │                                 │  Z = +19.3  │  │   │
      │   │                                 └─────────────┘  │   │
  0.0 └───┴──────────────────────────────────────────────────┴───┘
      │ [A0 (7.5,7.5)]                           [A3 (276.5,7.5)]│
      0  15.0                                             269.0 284.0  Plate X (mm)
```

### Corner ArUco Fiducials (`DICT_4X4_50`, $15 \times 15\text{ mm}$)

Printable markers are stored in [`img cache/`](../img%20cache/).

| Marker ID | Corner Location | Ground-Truth Center `(Plate X, Y)` | Phase 2 Motor Waypoint `(X, Y)` |
| :---: | :--- | :--- | :--- |
| **`0`** | Bottom-Left | `(7.5, 7.5) mm` | `(0.0, 0.0) mm` |
| **`1`** | Top-Left (Primary) | `(7.5, 159.9) mm` | `(0.0, 115.0) mm` |
| **`2`** | Top-Right | `(276.5, 159.9) mm` | `(215.0, 115.0) mm` |
| **`3`** | Bottom-Right | `(276.5, 7.5) mm` | `(215.0, 0.0) mm` |

### Sorting / Laydown Zones & Vertical Heights

The base-plate reference depth is `base_plate_z_down_mm = 75.45 mm`, so any surface at elevation $Z_{\text{up}}$ maps to motor descent:

$$Z_{\text{down}} = 75.45 - Z_{\text{up}} - (\text{stack\_count} \times 20.0)\text{ mm}$$

| Zone Key | Destination Rule | Plate `(X, Y)` | Surface $Z_{\text{up}}$ | Layer 0 Motor $Z_{\text{down}}$ |
| :--- | :--- | :--- | ---: | ---: |
| `red` | Plastic red cubes | `(250.2, 115.0) mm` | `6.35 mm` | `69.10 mm` |
| `green` | Plastic green cubes | `(210.2, 115.0) mm` | `6.35 mm` | `69.10 mm` |
| `blue` | Plastic blue cubes | `(170.2, 115.0) mm` | `6.35 mm` | `69.10 mm` |
| `aluminum` | Any cube classified `aluminum` ($> 17.50\text{ g}$) | `(224.6, 44.5) mm` | `19.30 mm` | `56.15 mm` |

### Block Mass Classes ($20 \times 20 \times 20\text{ mm}$ Cubes)

All blocks are classified into one of 4 valid mass bins (there is no reject bin; aluminum overrides color routing):

| Mass Class | Nominal Mass | Accepted Range | Routing Destination |
| :--- | ---: | :--- | :--- |
| `low_infill` | `2.46 g` | $\le 4.75\text{ g}$ | Color stack (`red` / `green` / `blue`) |
| `med_infill` | `7.05 g` | $4.75\text{ – }8.40\text{ g}$ | Color stack (`red` / `green` / `blue`) |
| `high_infill` | `9.75 g` | $8.40\text{ – }17.50\text{ g}$ | Color stack (`red` / `green` / `blue`) |
| `aluminum` | `21.60 g` | $> 17.50\text{ g}$ | Raised Aluminum Pedestal (`aluminum`) |

---

## 4. Runtime Configuration & CLI Options

Launch the Tier 2 orchestrator via [`gantry_robot/pi_controller/main.py`](../gantry_robot/pi_controller/main.py):

| Flag | Default | Purpose |
| :--- | :--- | :--- |
| `--mock-hardware` | `False` | Run full pipeline with synthetic OpenCV renderer & simulated ESP32 motion/load cell |
| `--port` | `/dev/ttyUSB0` | Preferred ESP32 serial port (auto-detects `/dev/ttyUSB*`, `/dev/ttyACM*`, `COM*` if absent) |
| `--baud` | `115200` | Serial baud rate |
| `--camera-index` | `0` | Preferred V4L2 camera index (falls back via sysfs UVC discovery) |
| `--ws-host` | `0.0.0.0` | Bind address for HTTP dashboard & WebSocket server |
| `--ws-port` | `8765` | Port for HTTP dashboard, REST API, and WebSockets |
| `--auto-start` | `False` | Automatically trigger `START_SCAN` after startup |
| `--debug` | `False` | Enable verbose `DEBUG` logging (includes raw serial TX/RX) |

Persistent runtime settings written alongside the Python package:
- `gantry_robot/pi_controller/servo_trim.json` — saved wrist servo neutral offset (`servo_zero_offset_deg`).
- `gantry_robot/pi_controller/gamepad_mapping.json` — saved Xbox Series X\|S axis/button bindings and feel tuning.

---

[← Back to README](../README.md) · [Next: Vision & Eye-in-Hand Kinematics →](vision_and_kinematics.md)
