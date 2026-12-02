[← Back to README](../README.md)

# Validation Suite, Diagnostic Reports & Bench Utilities

This guide documents HUE-DINI's automated multi-trial validation framework, streaming Voronoi orthomosaic stitcher, single-run diagnostic logging, and standalone hardware/system bench test scripts.

**Primary source files:** [`gantry_robot/pi_controller/validation.py`](../gantry_robot/pi_controller/validation.py), [`gantry_robot/pi_controller/report_logger.py`](../gantry_robot/pi_controller/report_logger.py), [`gantry_robot/integration_test_hardware.py`](../gantry_robot/integration_test_hardware.py), [`gantry_robot/integration_test_system.py`](../gantry_robot/integration_test_system.py)

---

## 1. Automated Multi-Trial Validation & De-Sort Suite

Launched from the dashboard's **Validation** tab (`START_VALIDATION`), the validation runner executes unattended multi-trial stress tests that repeatedly sort, verify, recover, and randomly re-scatter cubes across the course while recording quantitative metrics and stitched overhead photos.

> [!IMPORTANT]
> **Blind-Runtime Design Invariant:**
> During every validation trial, the sorting state machine and OpenCV vision pipeline remain **completely blind** to ground-truth expectations (such as expected cube counts, prior de-sort coordinates, or the assumption that the aluminum cube is painted red). All ground-truth comparisons and aluminum confusion matrices are computed strictly post-hoc inside `ValidationAnalytics`.

### Per-Trial Execution Loop

```mermaid
flowchart LR
    T1["1. Phase 2 Calibration (Trial 1 or every trial)"] --> T2["2. Initial 6-Point Scan + BEFORE Mosaic"]
    T2 --> T3["3. Blind Sort Loop (continue_on_pick_error=True)"]
    T3 --> T4["4. Reversed Final Verification Scan + AFTER Mosaic"]
    T4 --> T5{"Leftover Cubes?"}
    T5 -- "Yes & recovery enabled" --> T6["5. Recovery Sort Pass"]
    T5 -- "No" --> T7
    T6 --> T7{"More Trials & Not Stopped?"}
    T7 -- "Yes" --> T8["6. DeSortPlanner -> Random Spaced Floor Scatter"]
    T8 --> T1
    T7 -- "No" --> T9["Park, Auto-Tare, Aggregate Suite & TADA Chime"]
```

### Configuration (`ValidationConfig`)

| Setting | Default | Range / Behavior |
| :--- | :--- | :--- |
| `num_trials` | `5` | `1..100` trials (graceful early exit via `STOP_VALIDATION` after current trial) |
| `min_cube_spacing_mm` | `44.0 mm` | `34.0..58.0 mm`; relaxes cleanly in `2 mm` steps down to `36 mm` if needed |
| `recalibrate_each_trial` | `True` | Re-homes and runs full 4-ArUco + Z-tilt calibration on every trial |
| `random_rotations` / `rotation_max_deg` | `True` / `85.0°` | Randomizes cube yaw during de-sorting |
| `allow_aluminum_pedestal_scatter` | `True` | Allows cubes to land cleanly inset (`>= 16.5 mm` from edges) on the raised pedestal, or strictly `>= 22.0 mm` outside it so cubes never straddle the `12.95 mm` step |
| `attempt_recovery_sort` | `True` | Runs `RECOVERING` pass on any cube flagged by `FINAL_SCANNING` |
| `expected_counts_by_color` | `{"red": 4, "green": 3, "blue": 3}` | Standard 10-cube evaluation set (including 1 red aluminum cube) |
| `solenoid_cooldown_s` | `0.5 s` | Inter-drop thermal cooldown pause during de-sort |

### Core Validation Components

- **Streaming Voronoi Orthomosaic Stitcher (`CourseMosaicStitcher`):**
  - Renders top-down mosaics of the full $284.0 \times 167.4\text{ mm}$ plate at `3.0 px/mm` (`852 × 502` px) using only a fixed **~1.2 MB** BGR buffer (no raw frames kept in RAM on the Pi Zero W).
  - For each pixel, keeps the tile whose camera optical center is closest in squared Euclidean distance (Voronoi seam blending), eliminating perspective parallax at tile edges.
  - Saves 4 JPEGs per trial (`before_raw`, `before_annotated`, `after_raw`, `after_annotated`) with course outlines, ArUco footprints, laydown zones, ground-truth dashed boxes, detected centroids, and leftover warning circles.

- **Final Verification Scan (`_run_final_verification_scan`):**
  - Sweeps the 6 scan grid points in **reverse order** (starting from the laydown side to avoid deadhead travel).
  - Projects detections using stack-top heights and matches them against active stack zones (`15.0 mm` radius for aluminum with color check against placed aluminum layers; `26.0 mm` radius for color stacks). Anything unmatched is flagged as a leftover cube.

- **Collision-Free De-Sorter (`DeSortPlanner`):**
  - `sample_random_targets()` builds a `6 mm` candidate lattice verified for gripper/camera travel limits, pedestal step clearance, `>= 36 mm` clearance from ArUco markers, visibility inside the 6-point scan grid (`64 px` margin), and mutual solenoid OBB clearance across candidate rotations.
  - `plan_desort_steps()` unstacks round-robin across zones (`red -> green -> blue -> aluminum`) while preserving CAD Y-boom safety, visually re-centering stack tops (`_desort_recenter_stack_top`) if an unstack pick encounters an early force spike.

- **Post-Hoc Analytics (`ValidationAnalytics`) & Disk Artifacts (`ValidationSuiteStore`):**
  - Evaluates per-cube placement times (median, mean, min, max, std, P95, cubes/min throughput), phase breakdowns, GT position/angle error (from Trial 2 onward using prior de-sort targets), fine-alignment hit rate & residual error, first-try pick rate, pick/drop retries, load-cell confusion matrix (`TP`, `TN`, `FP`, `FN`, accuracy, precision, recall, specificity, F1, `min(Al) - max(Plastic)` decision margin, repeat-weigh drift), and **14 × 9 spatial error heatmaps** across 6 layers (`all_errors`, `detection`, `pick`, `fine_align`, `load_cell`, `coverage`).
  - Persisted under `gantry_robot/validation_runs/suite_<YYYYMMDD_HHMMSS>/`:
    - `suite_summary.json` & `suite_summary.md`
    - `trials.csv` & `cubes.csv` (downloadable directly from the dashboard Analytics modal)
    - `trials/trial_NNN.json` (including persistent `human_review` verdicts/notes) and `trials/trial_NNN_<kind>.jpg`

---

## 2. Single-Run Diagnostic Reports

Every standard autonomous run (`START_SCAN`) is automatically logged by [`RunReportRecorder`](../gantry_robot/pi_controller/report_logger.py) to `gantry_robot/reports/run_<YYYYMMDD_HHMMSS>.{json,md}`:
- Complete Phase 2 calibration record (mode, markers, pixel scale, camera skew, plate yaw, RMS/max residuals, affine matrix, camera origin, and gripper offsets).
- Per-waypoint scan detections and deduplicated block catalog.
- Per-block `PickActionRecord` timings (`fine_align_s`, `pick_tare_s`, `weigh_s`, `stack_s`, `duration_s`), fine-align deltas, tare success, measured mass/class, stack targets, and pick/drop retry counts.
- Full chronological serial command log (`TX`, `RX`, latency in ms) — which powers the dashboard's **3D Run Replay** scrubber — plus timestamped event logs.

---

## 3. Standalone Test & Bench Utilities

All utility scripts live in [`gantry_robot/`](../gantry_robot/):

| Script | Purpose | Example Usage |
| :--- | :--- | :--- |
| [`integration_test_hardware.py`](../gantry_robot/integration_test_hardware.py) | 6-stage physical bench suite on Pi Zero W: TMC2209 UART `SETUP`/`STATUS`, solenoid + servo check, HX711 `TARE`/`WEIGH`, 3-axis homing, coordinated `MOVE`, and UVC camera ArUco/HSV test | `sudo systemctl stop gantry-controller && python3 integration_test_hardware.py` |
| [`integration_test_system.py`](../gantry_robot/integration_test_system.py) | Zero-dependency RFC 6455 WebSocket integration test verifying telemetry broadcast and remote commands against a running Tier 2 server | `python3 integration_test_system.py --host 127.0.0.1 --port 8765` |
| [`test_axis.py`](../gantry_robot/test_axis.py) | Single-axis jog + sensorless homing diagnostic with configurable `--current`, `--speed`, `--sens`, `--jog_steps` (auto-sleeps drivers on exit) | `python3 test_axis.py --axis s2 --current 480 --speed 2800 --sens 56 --jog_steps 1000` |
| [`sweep_homing.py`](../gantry_robot/sweep_homing.py) | Automated StallGuard4 `SGTHRS` sensitivity sweeper (supports `--interactive` trip logging) for calibrating new motor/mechanical builds | `python3 sweep_homing.py --axis s1 --dir - --start 80 --end 40 --step 5 --backoff 1000` |
| [`stress_test_s2.py`](../gantry_robot/stress_test_s2.py) | 10-cycle Y-axis (`S2`) repeatability jog-and-home stress test reporting timing and `SG_RESULT` per cycle | `python3 stress_test_s2.py` |
| [`sleep_motors.py`](../gantry_robot/sleep_motors.py) | Quick emergency/bench helper sending `sleep` to `/dev/ttyUSB0` to cut stepper holding power immediately | `python3 sleep_motors.py` |
| [`compile_onshape_glb.py`](../gantry_robot/compile_onshape_glb.py) | Offline Onshape `V3 Gantry.glb` compiler that aligns CAD axes, assigns kinematic Stages 0–4, decimates heavy COTS subparts, and outputs `pc_dashboard/assets/v3_gantry_compiled.{bin,json}` | `python compile_onshape_glb.py` |

---

[← Previous: Dashboard & Teleop](dashboard_and_teleop.md) · [Back to README](../README.md)
