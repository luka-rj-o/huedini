[← Back to README](../README.md)

# State Machine, 2.5D CAD Path Planning & Fault Recovery

This guide covers HUE-DINI's operational state machine, the 6-phase autonomous sorting cycle, the 2.5D CAD-envelope shortest-path planner, force-guarded pick/drop retries, and multithreaded execution model.

**Primary source files:** [`gantry_robot/pi_controller/state_machine.py`](../gantry_robot/pi_controller/state_machine.py), [`gantry_robot/pi_controller/kinematics.py`](../gantry_robot/pi_controller/kinematics.py)

---

## 1. Operational State Diagram

```mermaid
stateDiagram-v2
    [*] --> IDLE : Boot + WIN95 chime + preview frame

    IDLE --> CALIBRATING : START_SCAN / HOME_ALL / START_VALIDATION
    IDLE --> MANUAL : TOGGLE_MANUAL_MODE (Switch 3 / UI / Xbox MENU)

    CALIBRATING --> SCANNING : 4-ArUco + Z-Tilt done
    CALIBRATING --> IDLE : Manual HOME_ALL complete

    SCANNING --> PLANNING : 6-point scan complete
    PLANNING --> PICKING : CAD-safe queue built

    PICKING --> WEIGHING : Guarded pick + lift to weigh pose
    WEIGHING --> STACKING : 2-3 sample mass classified
    STACKING --> PICKING : Next block (re-planned)
    STACKING --> COMPLETE : All blocks stacked (Standard Run) + TADA chime

    STACKING --> FINAL_SCANNING : Validation Trial Sort Done
    FINAL_SCANNING --> RECOVERING : Leftovers found
    FINAL_SCANNING --> DESORTING : Course clear (next trial)
    FINAL_SCANNING --> COMPLETE : Final trial complete
    RECOVERING --> DESORTING : Recovery sort done
    DESORTING --> CALIBRATING : Next trial (recal enabled)
    DESORTING --> SCANNING : Next trial (recal disabled)

    COMPLETE --> CALIBRATING : START_SCAN / START_VALIDATION
    COMPLETE --> MANUAL : TOGGLE_MANUAL_MODE
    MANUAL --> IDLE : Exit MANUAL (stop_velocity + MANUAL_OFF chime)

    CALIBRATING --> PAUSED : PAUSE
    SCANNING --> PAUSED : PAUSE
    PICKING --> PAUSED : PAUSE
    STACKING --> PAUSED : PAUSE
    PAUSED --> SCANNING : RESUME (restores prior state)

    IDLE --> ESTOPPED : EMERGENCY_STOP / HW Switch 2
    PICKING --> ESTOPPED : EMERGENCY_STOP / HW Switch 2
    MANUAL --> ESTOPPED : EMERGENCY_STOP / HW Switch 2
    ESTOPPED --> IDLE : RESET / WAKE_MOTORS / FREE_MOTORS
    ERROR --> IDLE : RESET
```

Any active autonomous state (`CALIBRATING`, `SCANNING`, `PLANNING`, `PICKING`, `WEIGHING`, `STACKING`, `FINAL_SCANNING`, `RECOVERING`, `DESORTING`, `PAUSED`) can also be handed off cleanly to `MANUAL` via `_ManualModeInterrupt`, saving an interrupted run report and switching into Xbox teleoperation safely.

---

## 2. The 6-Phase Autonomous Sorting Cycle

### Phase 1: `IDLE`
- Connects to the ESP32 (`STEPS`, `servo offset`, `SETUP`), plays the `WIN95` boot chime on the steppers, captures an initial stationary preview frame, and starts the background live-preview, command-worker, gamepad, and telemetry threads.
- Waits for `START_SCAN` (from the dashboard, `huedini>` CLI, or hardware Start switch `LS_1`), `START_VALIDATION`, or `TOGGLE_MANUAL_MODE`.

### Phase 2: `CALIBRATING`
1. Homes `Z -> X -> Y` via TMC2209 StallGuard4 (`HOME`).
2. Steps clear of the mechanical stops (`Y = 10.0 mm`, `Z = 10.0 mm`, `A = 0°`) and performs an initial HX711 auto-tare so bumper preload never biases the load cell.
3. Executes the 4-corner ArUco registration (`#1 -> #2 -> #3 -> #0`), pure-X auto-scale steps at Corners `#1` and `#2`, and live Z-tilt captures at $Z = 40\text{ mm}$ (see [Vision & Eye-in-Hand Kinematics](vision_and_kinematics.md#2-phase-2-multi-corner-aruco--live-z-tilt-calibration)).

### Phase 3: `SCANNING`
- Sweeps a **6-point (3×2) column-serpentine grid** at $Z_{\text{scan}} = 0.0\text{ mm}$ (`A = 0°`):
  ```text
  (20, 0) -> (20, 65) -> (108, 65) -> (108, 0) -> (196, 0) -> (196, 65) mm
  ```
- Starting at `Y = 0.0` guarantees clean rear-row coverage, while ending at `(196, 65)` positions the gantry right over the laydown zones so Phase 4 shortest-path planning radiates outward with zero deadhead return.
- Detections are projected to Plate space, re-projected if resting on the elevated aluminum pedestal, and deduplicated within `18.0 mm` into `WorldCatalogAndPlanner.blocks`.

### Phase 4: `PLANNING`
- Invokes `WorldCatalogAndPlanner.compute_pick_sequence()` from the current EE plate coordinate to generate a collision-free, minimum-cost 3D pick sequence (detailed in [Section 3](#3-25d-cad-envelope-beam-search-path-planner)).
- Re-plans dynamically after every block placement or staging action so the queue adapts immediately if a block weighs in as unexpected aluminum or triggers a zone blocker.

### Phase 5: `PICKING` & `WEIGHING`

Each block undergoes a tightly controlled pick-and-weigh sequence designed for millimeter repeatability and sub-gram load-cell accuracy:

1. **Phase 5A — Camera Fine Alignment (`_fine_align_block_with_camera`):**
   - Moves the eye-in-hand camera above the cataloged block at stack-safe `transit_z` (automatically elevating to `Z = 0` for rear-edge blocks where `cam_my < -2 mm`, elevated pedestal blocks, or retry `>= 2`).
   - Runs full-resolution single-color HSV detection with contour purity trimming (`expected_area_px`).
   - Enforces strict spatial association (`<= 8.5 mm` nominal, `<= 22.0 mm` on retry) and explicitly rejects detections belonging to already-stacked blocks (`<= 22 mm`) or closer neighboring blocks so adjacent cubes cannot hijack the target.
   - Keeps refined angle within `±45°` of prior estimate to avoid 90° aspect swaps, and updates systematic fine-alignment drift tracking (`record_fine_alignment_drift`).

2. **Safe Grasp Angle & Symmetric Conditioning Dip:**
   - `_select_safe_pick_servo_angle()` compares the base square grasp angle vs. `+90°` (within `servo_max_logical_deg = 90°`) so the protruding solenoid body points away from active stacks and unpicked neighbors.
   - Moves horizontally at `transit_hover_z` with wrist at `A = 0°`, then performs a **symmetric conditioning dip** (rotates servo first, descends to `pre_tare_dip_z`, lifts back to `weigh_z <= 15.0 mm`, then rotates wrist to `0°`—decoupling Z motion and servo motion to prevent 5 V rail load spikes).
   - **Pre-Pick Auto-Tare:** Tares the HX711 at `(grip_mx, grip_my, weigh_z, A = 0°)` after `>= 0.30 s` settle—matching the exact mechanical cantilever pose and hysteresis direction used during `WEIGHING`.

3. **Force-Guarded Soft Pick & Misalignment Retry:**
   - Rotates servo to `servo_angle`, descends to `open_z` (`pick_z_down - 24 mm`), opens the NC solenoid jaws (`GRIP 0`), and issues a single continuous force-guarded `PRESS` at `26.0 mm/s` (`feedrate_pick_guard_mm_s`) down to `pick_z_down - 0.2 mm` (`pick_floor_clearance_mm`):
     - **Early-collision guard band** above `pick_z_down - 4.5 mm`: trips at `85.0 g` (`pick_guard_force_g`).
     - **Floor touch cap** inside final window: gentle `20.0 g` (`pick_soft_force_g`), ramping down to `8.0 mm/s` in firmware.
   - **Misalignment Recovery:** If upward force trips above `pick_z_down - 4.5 mm` (jaws struck the top rim of a misaligned cube), the gantry retracts, closes jaws, re-centers with the camera (including a double-check frame if residual error `> 2.5 mm`), and retries up to `max_pick_misalign_retries = 3` times (4 total attempts).
   - On clean seating, closes the NC jaws (`GRIP 1`), lifts back along the identical upward trajectory to `(weigh_z, A = 0°)`, and settles `weigh_settle_s = 0.35 s`.

4. **Phase 5B — Multi-Sample Weighing:**
   - Takes two `WEIGH` readings (each an ESP32 trimmed mean of 5 fresh HX711 samples after 1 flush).
   - If `|w1 - w2| > 0.75 g`, takes a third reading and uses the **median** of `[w1, w2, w3]`; otherwise averages `(w1 + w2) / 2`.
   - Classifies the cube via `config.classify_mass()` (`low_infill`, `med_infill`, `high_infill`, or `aluminum`).

### Phase 6: `STACKING`
1. Routes `aluminum` cubes to the raised aluminum pedestal (`224.6, 44.5, 19.3 mm`) and plastic cubes to their matching color stack (`red`, `green`, `blue`).
2. Runs **defense-in-depth obstruction and CAD boom-hazard checks** (`find_zone_obstruction` within `26.0 mm` and `would_stack_create_boom_hazard`). If either triggers, diverts the held block to an optimal temporary staging spot (`find_staging_spot`) and re-prioritizes the blocking cube on the next iteration.
3. Lifts to `_safe_transit_z_down()` (enforcing at least **`+8.0 mm`** clearance above the tallest active stack) and blends XY transit with pre-drop Z positioning (`drop_z_down - 12.0 mm`, `A = 0°`).
4. Executes a continuous force-guarded drop `PRESS` at `28.0 mm/s` (`feedrate_drop_guard_mm_s`, up to `drop_press_max_mm = 2.5 mm` seating travel):
   - Guard threshold above `drop_z_down - 9.0 mm`: `95.0 g + held_mass_g`.
   - Final seating threshold: `120.0 g + held_mass_g` so the cube is firmly pinned before `GRIP 0` release.
   - Retries up to `max_drop_collision_retries = 3` times on unexpected early contact.
5. Opens jaws (`GRIP 0`), retracts straight up to clear the newly heightened stack before any XY motion, closes jaws (`GRIP 1`) to de-energize the solenoid, and commits the layer.
6. After the final block, parks at `(20.0, 30.0, 0.0) mm`, auto-tares, sets state to `COMPLETE`, and plays the `TADA` stepper victory chime.

---

## 3. 2.5D CAD-Envelope Beam-Search Path Planner

`WorldCatalogAndPlanner.compute_pick_sequence()` solves the coupled **shortest-tour + geometric collision-avoidance** problem using a beam search (`beam_width = 24`) backed by exact moving-stage footprints extracted from the Onshape V3 assembly (`v3_gantry_compiled.bin`).

### Moving-Stage CAD Clearance Envelopes (`_min_cad_z0_over_zone`)

For any candidate end-effector pose `(ee_x, ee_y, z_down, ee_angle_deg)` relative to a $20 \times 20\text{ mm}$ stack footprint `(zone_x ± 10, zone_y ± 10)`:

| # | Moving CAD Structure | Footprint Relative to EE (mm) | Base Clearance $Z_0$ at `Z_down = 0` |
| :-: | :--- | :--- | ---: |
| 1 | `zStage` Main Y-Boom & Linear Rail | `X ∈ [ee_x - 62, ee_x - 38]`, `plateY ∈ [10, 146]` | `118.9 mm` |
| 2 | `zStage` Front Boom End-Cap | `X ∈ [ee_x - 64, ee_x - 41]`, `plateY ∈ [146, 171.5]` | `114.9 mm` |
| 3 | `yStage` Boom Clamp & Low Carriage Plate | `X ∈ [ee_x - 57, ee_x - 15]`, `Y ∈ [ee_y - 18, ee_y + 22]` | `111.4 mm` |
| 4 | `yStage` Upper Camera Arm & Guide | `X ∈ [ee_x - 24, ee_x + 13]`, `Y ∈ [ee_y + 22, ee_y + 68]` | `125.8 mm` |
| 5 | `eeStage` Radial Body Guard | $\text{dist}(\text{EE}, \text{zone}) < 33.0\text{ mm}$ | `92.7 mm` |
| 6 | Protruding Solenoid + Open Plunger OBB | Oriented along $\phi = 45^\circ + \theta_{\text{EE}}$, $u \in [18, 53]\text{ mm}$, $|v| \le 8.5\text{ mm}$, pad $4.0\text{ mm}$ | `92.7 mm` |

Maximum safe stack height at `zone` for a given pose is:

$$N_{\max} = \left\lfloor \frac{Z_0 - (Z_{\text{down}} + 3.5_{\text{overtravel}}) - 5.0_{\text{margin}} - Z_{\text{zone,up}}}{20.0} \right\rfloor$$

### Cost Function & Dead-End Pruning

At each beam step, every remaining cube $i$ is checked for pick safety across its symmetric angles, drop-layer safety against existing stacks, and **future-reachability safety** (ensuring raising stack $d_i$ will not trap any unpicked block or future drop layer):

$$\Delta J = \underbrace{d_{\text{XY}}(\text{cur} \to b_i \to \text{end})}_{\text{XY travel}} + \underbrace{1.8\,d_Z}_{\text{weighted Z stroke}} + P_{\text{stage}} + 22\,N_{\text{close}} - 18\,\mathbb{I}_{\text{blocker}} + 0.06(n-s)\,d_{\text{laydown}} + P_{\text{prio/def}}$$

- **3rd-Blue-Last Rule:** Because the Blue stack (`X = 170.2`) sits underneath the Y-boom shadow (`X - 54 mm`) when the EE drops onto the Aluminum pedestal (`X = 224.6`), the planner reserves the 3rd blue cube until all non-blue cubes (including any unidentified aluminum cube) are stacked.
- **Staging & Anti-Cycle Guards:** If a destination is blocked or boom-shadowed, `find_staging_spot()` searches a 6-tier $8\text{ mm}$ lattice (requiring `> 39.5 mm` zone clearance, camera + gripper reachability, pedestal step avoidance, and boom safety). `_run_sort_loop()` enforces `pair_stage_counts <= 2`, tracks `no_progress_stages`, and breaks mutual cycles cleanly.

---

## 4. Concurrency & Command Dispatch Model

`GantryStateMachine` isolates networking, motion, vision, and gamepad I/O across 6 cooperative threads:

| Thread | Module / Method | Responsibility |
| :--- | :--- | :--- |
| `TelemetryServer` asyncio loop | `telemetry_server.py` | Serves HTTP dashboard, REST API, and RFC 6455 WebSocket clients with coalescing delta-frame broadcasts |
| `_command_worker_loop` | `state_machine.py` | Sequentially executes queued dashboard/CLI commands; coalesces consecutive same-axis `JOG_AXIS` clicks; deduplicates `HOME_ALL` / `TARE_SCALE` / `WEIGH_BLOCK` |
| `_MainLoop` | `state_machine.py` | Executes full autonomous sorting cycles (`_run_full_cycle`) and multi-trial validation suites (`_run_validation_suite`) |
| `_live_vision_loop` | `state_machine.py` | Streams ~2.2 FPS Eco/Full preview when idle with active clients; yields immediately during motion or commands |
| `_teleop_loop` + `xbox-evdev-reader` | `state_machine.py`, `gamepad.py` | Polls Xbox controller and streams 20 Hz `VEL` commands in `MANUAL` mode |
| `esp32-event-monitor` | `serial_bridge.py` | Non-blockingly drains unsolicited `EVENT:*` hardware switch notifications and runs 25 s idle `PING` keepalives |

> [!TIP]
> `EMERGENCY_STOP`, `RESET`, `STOP_VALIDATION`, and `TELEOP_BROWSER_INPUT` bypass the command queue immediately inside `_on_user_command()` so safety stops and live browser gamepad inputs never experience queue latency.

---

[← Previous: Vision & Kinematics](vision_and_kinematics.md) · [Back to README](../README.md) · [Next: ESP32 Firmware & I/O →](esp32_firmware_and_io.md)
