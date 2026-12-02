[← Back to README](../README.md)

# ESP32 Firmware, Hardware I/O & Serial Protocol

Tier 3 is an ESP32 DevKit running deterministic C++ firmware (`-O2` via PlatformIO) that drives 3× TMC2209 steppers, an MG90S wrist servo, a 12V normally-closed solenoid gripper, an HX711 load cell, and three debounced hardware panel switches over a 115200-baud ASCII serial link.

**Primary source files:** [`gantry_robot/esp32_firmware/esp32_firmware.ino`](../gantry_robot/esp32_firmware/esp32_firmware.ino), [`gantry_robot/esp32_firmware/platformio.ini`](../gantry_robot/esp32_firmware/platformio.ini), [`gantry_robot/pi_controller/serial_bridge.py`](../gantry_robot/pi_controller/serial_bridge.py), [`HUE-DINI-NOV3.pdf`](../HUE-DINI-NOV3.pdf)

---

## 1. Hardware Pinout & Electrical I/O

### GPIO Mapping (per `HUE-DINI-NOV3` Schematic)

| Subsystem | Signal / Axis | ESP32 GPIO | Details |
| :--- | :--- | :---: | :--- |
| **Axis 1 (`S1` / X)** | `STEP` / `DIR` / `DIAG` | `25` / `26` / `32` | TMC2209 UART addr `0b00` (`MS1=L, MS2=L`), `DIAG` `INPUT_PULLDOWN` |
| **Axis 2 (`S2` / Y)** | `STEP` / `DIR` / `DIAG` | `27` / `14` / `33` | TMC2209 UART addr `0b01` (`MS1=H, MS2=L`), `DIAG` `INPUT_PULLDOWN` |
| **Axis 3 (`S3` / Z)** | `STEP` / `DIR` / `DIAG` | `18` / `19` / `22` | TMC2209 UART addr `0b10` (`MS1=L, MS2=H`), `DIAG` `INPUT_PULLDOWN` |
| **TMC2209 Shared Bus** | `UART RX` / `UART TX` | `16` / `17` | `HardwareSerial(1)` @ 115200 baud, 1 kΩ resistor between TX and RX, `R_SENSE = 0.11 Ω` |
| **TMC2209 Enable** | `PIN_EN` | `23` | Active-LOW (`LOW` = drivers enabled, `HIGH` = asleep/free) |
| **Wrist Servo ($\theta$)** | `PIN_SERVO` | `13` | MG90S PWM `500..2400 µs`, logical `0..180°` + `servoZeroOffsetDeg` (`+6.0°`) |
| **NC Solenoid Gripper** | `PIN_RELAY` | `4` | Active-HIGH relay opens NC jaws (`GRIP 0`); `LOW` de-energizes to hold closed (`GRIP 1`) |
| **HX711 Load Cell** | `DT` / `SCK` | `35` / `12` | `GPIO 35` input-only; calibrated `hx711ScaleFactor = 629.2 counts/g` |
| **Switch 1 (`LS_1`)** | Start (`PIN_SWITCH_START`) | `21` | `INPUT_PULLUP` active-LOW, `50 ms` debounce -> emits `EVENT:START_BTN` |
| **Switch 2 (`LS_2`)** | E-Stop (`PIN_SWITCH_ESTOP`) | `5` | `INPUT_PULLUP` active-LOW, `20 ms` debounce -> immediately sleeps motors, cuts relay, emits `EVENT:ESTOP` |
| **Switch 3 (`LS_3`)** | Mode Toggle (`PIN_SWITCH_CHIME`) | `2` | `INPUT_PULLUP` active-LOW, `50 ms` debounce -> emits `EVENT:MODE_BTN` (Auto ↔ Manual) |

> [!NOTE]
> On boot (`setup()`), firmware disables the ESP32 brownout detector (`RTC_CNTL_BROWN_OUT_REG = 0`) and loop task watchdog (`disableLoopWDT()`) so transient stepper current surges or long homing strokes never trigger spurious reboots. All drivers start disabled (`PIN_EN = HIGH`) with the relay OFF until `SETUP` or the first motion command runs, then emit `READY`.

---

## 2. TMC2209 Stepper Configuration & DDS Motion Engine

### Per-Axis Production Tuning

All axes run in **StealthChop2** (`en_spreadCycle(false)`) with **256× MicroPlyer interpolation** (`intpol(true)`), `multistep_filt(true)`, `TPOWERDOWN = 15` (~327 ms standstill delay), `iholddelay = 4`, and `TCOOLTHRS = 0xFFFFF`.

| Parameter | X-Axis (`S1`) | Y-Axis (`S2`) | Z-Axis (`S3`) |
| :--- | :--- | :--- | :--- |
| **Drive Mechanism** | T8×8 lead screw ($8\text{ mm/rev}$) | 20T GT2 belt ($40\text{ mm/rev}$) | T8×8 lead screw ($8\text{ mm/rev}$) |
| **Microstepping / Steps per mm** | `8×` → **`200.0 steps/mm`** | `8×` → **`40.0 steps/mm`** | `2×` → **`50.0 steps/mm`** |
| **Run / Hold Current** | `350 mA` / `0.50×` (`175 mA`) | `480 mA` / `0.35×` (`~168 mA`) | `450 mA` / `0.50×` (`225 mA`) |
| **Shaft Inversion (`shaft()`)** | `false` (`+X` right) | `true` (`+Y` forward) | `false` (`+Z` downward) |
| **Soft-Limit Travel Stroke** | `227.0 mm` | `128.0 mm` | `76.7 mm` (`69.10 mm` floor) |
| **Max Feed Speed** | `15000 steps/s` (`75.0 mm/s`) | `5200 steps/s` (`130.0 mm/s`) | `1750 steps/s` (`35.0 mm/s`) |
| **Peak S-Curve Accel** | `56000 steps/s²` (`280 mm/s²`) | `14400 steps/s²` (`360 mm/s²`) | `6000 steps/s²` (`120 mm/s²`) |
| **Homing Speed & `SGTHRS`** | `3200 steps/s` (`16 mm/s`), **`60`** | `2800 steps/s` (`70 mm/s`), **`56`** | `800 steps/s` (`16 mm/s`), **`68`** |
| **Pre-Home Pull-Away Backoff** | `5.0 mm` | `25.0 mm` | `10.0 mm` |
| **Cruise Crash `SGTHRS` (`moveSensitivity`)** | **`50`** ($\text{SG} \le 100$) | **`0`** (disabled for drift-free travel) | **`40`** ($\text{SG} \le 80$) |
| **Cruise Stall Settle Window** | `100 ms` | `450 ms` | `100 ms` |

### 50 kHz IRAM DDS S-Curve Engine
- Normal coordinated moves (`MOVE`), force-guarded presses (`PRESS`), manual step jogs, chimes, and continuous Xbox teleop (`VEL`) all execute on a **50 kHz hardware timer ISR** (`STEP_ISR_HZ = 50000`, `20 µs` tick) placed in IRAM (`onStepTimer`).
- Each active axis maintains a 32-bit phase accumulator (`ddsPhase += ddsInc`); phase overflow triggers simultaneous register-level stepping (`GPIO.out_w1ts` / `GPIO.out_w1tc`) with a cycle-counted exact **`2.00 µs`** pulse width (`480` cycles @ 240 MHz).
- Velocity profiles use two precomputed 64-entry raised-cosine S-curve LUTs (`sCurveAccelLut` and Newton-solved distance-domain `sCurveDecelLut`) updated smoothly from the main loop (`tickStepEngine`) while `syncAxisPosition()` keeps `AccelStepper` and `isrAxes[]` locked together.
- **Rear-Stop Servo Guard:** In both `MOVE` and `VEL`, wrist servo rotation is blocked/deferred whenever `Y < 10.0 mm` (`SERVO_SAFE_Y_MM`) so the end-effector never swings into the rear mechanical bumper.

---

## 3. Sensorless Homing & Crash Detection

### StallGuard4 Homing Sequence (`HOME`)
1. Verifies hardware E-Stop is clear and drivers have restored StealthChop + 256× `intpol` (settling `DRIVER_ENABLE_SETTLE_MS = 200 ms` if re-enabled).
2. Homes strictly in safe clearance order: **`Z (S3)` → `X (S1)` → `Y (S2)`**.
3. **Pre-Home Pull-Away:** If an axis is unhomed or already within `homeBackoffMm` of the bumper (`5 mm` X, `10 mm` Z, `25 mm` Y), it pulls away first with `SGTHRS = 0` to guarantee acceleration runway.
4. **Ramp & Blanking:** Accelerates linearly over `HOMING_RAMP_MS = 250 ms` from a gentle `1.6 mm/s` start to `homeSpeed`, ignoring `DIAG` during `HOMING_BLANKING_MS = 350 ms`.
5. **Debounced Stall Trip:** Requires continuous `DIAG == HIGH` for `600 µs` on Y or `150 µs` on X/Z. On Y, firmware also runs a non-blocking 5 ms raw UART `SG_RESULT` (`0x41`) cruise telemetry sampler for diagnostics without introducing step jitter.
6. **Post-Home Pull-Off (Y):** On Y origin home, pulls off `1.0 mm` smoothly before zeroing position.
7. Timeouts scale dynamically with axis stroke (`homingTimeoutMs`) so full-stroke X homing never falsely times out.

### Cruise-Speed Crash Detection (`isStalled`)
During `MOVE`, `PRESS`, and single-axis jogs, StallGuard crash detection only arms when:
- `moveSensitivity > 0`,
- live speed is $\ge 90\%$ of `maxSpeed` (`STALL_CHECK_SPEED_RATIO`),
- `maxSpeed` is $\ge 85\%$ of `homeSpeed` (`STALL_MIN_SPEED_RATIO_OF_HOME`), and
- the axis has cruised steadily for `stallSettleMs` (`100 ms` X/Z, `450 ms` Y).
- X/Z require 2 `DIAG HIGH` samples separated by $\ge 1\text{ ms}$ within `15 ms`; on stall, firmware immediately executes `sleepAll()` and returns `ERR:STALL_<X|Y|Z>`.

---

## 4. HX711 Load Cell, Guarded `PRESS` & Solenoid Thermal Safety

### Filtered Weighing (`TARE` & `WEIGH`)
- `sampleLoadCellFilteredRaw()` flushes stale/in-motion ADC readings (`1` flush), collects `5` fresh conversions (polling E-Stop and relay watchdog between samples), sorts them, trims the top/bottom quartiles, and outputs the trimmed mean plus `SPREAD` in grams.
- `TARE` automatically settles `150 ms` and re-samples once if initial `SPREAD > 1.5 g`.
- Positive weight reads `+grams` (hanging cube); upward compressive contact reads `-grams` (`deltaG < 0`).

### Two-Stage Force-Guarded Press (`PRESS`)
```text
PRESS Z<max_z_mm> D<seat_force_g> F<mm_s> [G<guard_force_g> S<guard_limit_z_mm>]
```
- Captures a fresh HX711 baseline after a 40 ms settle, then descends along a smooth S-curve.
- **Open-Air Friction Tracking:** Above `guardLimitZ - 24 mm`, gently tracks steady downward lead-screw friction (`|rawDeltaG| <= 65 g`) as the moving baseline while still guarding against gross collisions (`>= 180 g`).
- **Two-Stage Velocity Ramp:** Within `3.5 mm` of `guardLimitZ`, ramps peak speed down within Z's acceleration limit to `8.0 mm/s` so HX711 10 Hz latency never slams the load cell.
- **Guard vs. Seat Threshold:** Uses `G` (`guard_force_g`) inside `[guardLimitZ - 22 mm, guardLimitZ)` and switches to `D` (`seat_force_g`) below `guardLimitZ`. Upon contact, stops within `<= 3` microsteps and replies:
  ```text
  PRESSED Z:<actual_z> DF:<delta_g> HIT:<0|1> GUARD:<0|1>
  OK
  ```

### Dual Solenoid Thermal Protection
Because the 12V gripper is **Normally Closed**, it only consumes coil power when energized open (`PIN_RELAY = HIGH`):
1. **Hard Continuous Watchdog:** `RELAY_MAX_ON_MS = 15000 ms` forces `PIN_RELAY LOW` after 15 s continuous energization, as well as on any E-Stop, sleep, homing timeout, or teleop deadman timeout.
2. **Leaky-Bucket Duty-Cycle Budget:** Accumulates `+1.0 s/s` while energized, cools at `-0.6 s/s` while off, locks out open commands at `10.0 s` (`100%`) until cooled back down to `7.5 s` (`75%`), and reports `TH:<0..100>` in teleop `POS` replies.

---

## 5. Stepper Audio Chimes & Acoustic Tuning

`CHIME [TADA|WIN95|MANUAL_ON|MANUAL_OFF]` and `TUNE <X|Y|Z|ALL> <Hz> [ms] [ms_div] [mA]` synthesize 3-voice polyphonic audio directly on the X (`4×`), Y (`2×`), and Z (`1×`) steppers:
1. Snapshots exact TMC2209 registers (`GCONF`, `CHOPCONF`, `PWMCONF`, `IHOLD_IRUN`) and step positions on all 3 axes (`captureAxisSnapshot`).
2. Switches active voices into verified `SpreadCycle` (`en_spreadCycle(true)`, `intpol(false)`, `500 mA`) and drives exact frequencies via the 50 kHz DDS timer while bouncing step direction within safe excursion limits.
3. Silently unwinds every net microstep back to zero in StealthChop2 + 256× interpolation (`returnChimeOffsetSilently`) and restores exact pre-chime registers verified via `IFCNT` before replying `OK`.

---

## 6. Serial Protocol Reference (Pi Zero W ↔ ESP32 @ 115200 Baud)

### Automated Tier 2 Protocol Commands

| Command | Arguments | Reply Format | Description |
| :--- | :--- | :--- | :--- |
| `PING` | — | `OK` | Fast liveness & USB URB health check |
| `SETUP` | — | `OK` / `ERR:TMC_SETUP_FAILED` | Enable `PIN_EN`, test TMC2209 UART on `S1..S3`, apply StealthChop defaults |
| `HOME` | — | `OK` / `ERR:HOME_FAILED_<X\|Y\|Z>` | Sensorless StallGuard4 home in order `Z -> X -> Y` |
| `MOVE` | `X<mm> Y<mm> Z<mm> A<deg> F<mm_s>` | `OK` / `ERR:STALL_<X\|Y\|Z>` / `ERR:ESTOP` | Coordinated S-curve move clamped to soft limits (all tokens optional) |
| `PRESS` | `Z<mm> D<g> F<mm_s> [G<g> S<mm>]` | `PRESSED Z:.. DF:.. HIT:.. GUARD:..` + `OK` | HX711 compressive force-guarded downward Z press |
| `GRIP` | `<0\|1> [NOWAIT]` or `INVERT` | `OK` | `0` = open (energize relay), `1` = close/hold NC; `NOWAIT` skips 150 ms settle |
| `TARE` | — | `TARED OFFSET:<raw> CHECK:<g> SPREAD:<g>` + `OK` | Filtered HX711 tare with vibration retry |
| `WEIGH` | — | `WEIGH_RAW:.. OFFSET:.. SPREAD:..`, `WEIGHT:<g>`, `OK` | Filtered HX711 mass sample in grams |
| `VEL` | `X<v> Y<v> Z<v> A<v> [ZMAX<mm> ZG<0\|1> ZF<g>]` | `POS X:.. Y:.. Z:.. A:.. G:.. ZG:.. DF:.. TH:..` + `OK` | Non-blocking 200 Hz continuous teleop velocity setpoint (`350 ms` deadman) |
| `VEL_STOP` | — | `POS ...` + `OK` | Smoothly decelerate teleop engine to rest and sync positions |
| `STATUS` | — | `POS X:.. Y:.. Z:.. A:.. GRIP:.. HOMED:<XYZ>` + `OK` | Current kinematics, grip state, and homed flags |
| `REGS` | — | `REGS S1..S3 ...` + `OK` | Full TMC2209 register dump (`GCONF`, `CHOPCONF`, `PWMCONF`, `DRV_STATUS`, `SGTHRS`, etc.) |
| `STEPS` | `X<spm> Y<spm> Z<spm>` | `OK` | Runtime steps/mm override per axis |
| `CHIME` | `[TADA\|WIN95\|95\|MANUAL_ON\|MANUAL_OFF]` | `OK` / `ERR:CANCELLED` | Play 3-voice stepper chime with exact position unwind |
| `TUNE` | `<X\|Y\|Z\|ALL> <Hz> [ms] [ms_div] [mA]` | `TUNE ...` + `OK` | Play acoustic calibration tone with position unwind |
| `SLEEP` | — | `OK` | Disable all steppers (`PIN_EN = HIGH`), clear homed flags, cut relay |
| `ESTOP` | — | `OK` | Immediate emergency stop: stop ISR, sleep drivers, cut relay |

### Unsolicited Events (ESP32 → Pi)
- `READY` — Emitted once at end of `setup()`.
- `EVENT:START_BTN` — Switch 1 (`GPIO 21`) pressed -> triggers `START_SCAN`.
- `EVENT:ESTOP` — Switch 2 (`GPIO 5`) pressed -> immediately halts firmware and latches `ESTOPPED` on Pi.
- `EVENT:MODE_BTN` — Switch 3 (`GPIO 2`) pressed -> triggers `TOGGLE_MANUAL_MODE`.

### Interactive Bench-Test CLI Commands (Lowercase, Idle Console / Serial Monitor)
`setup`, `sleep`, `help`, `l` (load cell read), `home [s1|s2|s3] [-]`, `s<1|2|3> <steps>`, `s<n> c<mA>`, `s<n> m<microsteps>`, `s<n> s<sgthrs>`, `s<n> v<speed>`, `s<n> a<accel>`, `s<n> hv<speed>`, `s<n> hs<sgthrs>`, `s<n> r` (read `SG_RESULT`/`TSTEP`), `servo <deg>`, `servo offset <deg>`, `relay <on|off|sec>`, `chime [win95]`.

### Tier 2 Serial Bridge Resilience (`serial_bridge.py`)
`ESP32SerialBridge` wraps the USB-UART link with production hardening for the Pi Zero W's `cp210x` driver:
- **Background Event Monitor & Keepalive:** `esp32-event-monitor` polls every `25 ms` when the serial lock is free, dispatching unsolicited `EVENT:*` lines and sending a silent `PING` after `25 s` of inactivity (`IDLE_KEEPALIVE_INTERVAL_S`) to detect Linux USB URB `-EPIPE` stalls early.
- **Two-Stage Auto-Recovery (`_reconnect`):**
  1. *Stage 1 (Soft Reopen):* Reopens `/dev/ttyUSB*` with `DTR = False, RTS = False` and sends `PING`, `STEPS`, and `servo offset` — clearing Linux URB errors **without resetting the ESP32 or losing homed stepper coordinates**.
  2. *Stage 2 (Hard Reset Fallback):* If soft `PING` fails, toggles `RTS` to reboot the ESP32 cleanly, waits for `READY`, and replays `STEPS`, `SETUP`, and `servo offset`.
- **Idempotent Retry:** On `TimeoutError`, safe non-motion commands (`TARE`, `WEIGH`, `SETUP`, `STATUS`, `SLEEP`, `GRIP`, `STEPS`) retry automatically once after reconnecting.

---

[← Previous: State Machine & Planning](state_machine_and_planning.md) · [Back to README](../README.md) · [Next: Dashboard & Teleop →](dashboard_and_teleop.md)
