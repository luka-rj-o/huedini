[← Back to README](../README.md)

# Computer Vision, ArUco Calibration & Eye-in-Hand Kinematics

HUE-DINI uses a 100% classical OpenCV pipeline engineered to achieve sub-millimeter pick accuracy on a single-core Raspberry Pi Zero W (`armv6l`, 512 MB RAM) without neural networks or GPU acceleration.

**Primary source files:** [`gantry_robot/pi_controller/vision.py`](../gantry_robot/pi_controller/vision.py), [`gantry_robot/pi_controller/kinematics.py`](../gantry_robot/pi_controller/kinematics.py), [`gantry_robot/pi_controller/config.py`](../gantry_robot/pi_controller/config.py)

---

## 1. Camera Capture & Pi Zero W Optimization

### Stop-and-Capture Rule
- During autonomous cycles (`CALIBRATING`, `SCANNING`, `PICKING`, `FINAL_SCANNING`), the Pi **never** processes continuous video frames while the gantry is in motion.
- `capture_stationary_frame()` runs strictly after the ESP32 replies `OK` confirming mechanical rest, waits `scan_settle_s` (`0.25 s`, or `calibration_settle_s = 0.45 s` during Phase 2), flushes 3 buffered frames via `cap.grab()`, and reads 1 clean static $640 \times 480$ BGR frame.

### V4L2 Device Discovery & Stability
- `_discover_uvc_indices()` inspects `/sys/class/video4linux/video*` to automatically skip Raspberry Pi `bcm2835` / `rpi-hevc` codec & ISP nodes and prioritize real UVC capture index `0` nodes.
- On open, `v4l2-ctl` locks camera stability controls (`backlight_compensation=0`, `power_line_frequency=2`, `exposure_dynamic_framerate=0`) to suppress 60 Hz fluorescent beat flicker and exposure jumps.
- Both `capture_stationary_frame()` (3 attempts with `0.6 s` / `1.4 s` backoff) and `capture_live_frame()` (2.0 s reopen cooldown) automatically release stale file descriptors and re-enumerate if the UVC camera momentarily disconnects over USB.

### Idle Live Preview Modes (Eco vs. Full CV)
When idle and at least one dashboard client is connected, `_live_vision_loop()` streams at ~2.2 FPS (`0.45 s` period) and automatically yields whenever a user command or auto cycle starts:
- **Eco Mode (Default):** Calls `encode_fast_preview()` — draws the optical center crosshair in-place and encodes JPEG at quality `52`, saving ~70% CPU on the Pi Zero W.
- **Full CV Mode (`TOGGLE_LIVE_CV`):** Calls `process_live_frame()` — runs live ArUco detection + HSV block segmentation with angle vectors and HUD overlays at JPEG quality `70`.

---

## 2. Phase 2: Multi-Corner ArUco & Live Z-Tilt Calibration

Every autonomous cycle calibrates the exact transformation between **Motor Space** and **Fiducial Plate Space**, compensating for gantry assembly tolerances, camera housing rotation, course plate yaw, and optical-axis Z-tilt.

```mermaid
flowchart LR
    S1["1. Home Z, X, Y + Auto-Tare"] --> S2["2. Corner #1 Step Pair (fx+25, fy) -> (fx, fy)"]
    S2 --> S3["3. Initial Auto-Scale (Kx, Ky) + Z-Tilt @ Z=40 mm"]
    S3 --> S4["4. Scan Corners #2 (with step + Z-Tilt), #3, #0"]
    S4 --> S5["5. Iterative Joint Solve: K, Cam-Motor Skew & Plate Affine P = A*C + t"]
    S5 --> S6["6. Live Z-Tilt Solve -> Dynamic EE Offset Compensation"]
```

### Multi-Frame Median ROI Averaging & Shadow Recovery
- Markers use `cv2.aruco.DICT_4X4_50` with subpixel corner refinement (`CORNER_REFINE_SUBPIX`, `winSize=5`, `30` iterations, `0.01` accuracy).
- If raw grayscale detection finds no markers in dark corners or shadows, `_detect_raw_aruco()` automatically retries with `CLAHE(clipLimit=2.5, tileGridSize=(8, 8))`.
- `capture_averaged_aruco_fiducials()` captures `calibration_aruco_frames = 5` frames per corner: Frame 0 locates markers across the full frame; Frames 1–4 crop padded `±45 px` ROIs around each marker for fast Pi execution, then compute the **median $(u, v)$ centroid** and **circular mean orientation** across all 4 orthogonal marker edges (`_marker_angle_deg`).

### Step Auto-Scale & Skew Decoupling
- At Corner `#1` (`(0.0, 115.0) -> (25.0, 115.0) mm`) and Corner `#2` (`(190.0, 115.0) -> (215.0, 115.0) mm`), pure-X $25.0\text{ mm}$ motor steps measure rotation-invariant pixel scale:
  $$K_x = K_y = \frac{\sqrt{\Delta X^2 + \Delta Y^2}}{\sqrt{(u_2 - u_1)^2 + (v_2 - v_1)^2}}$$
- Comparing the observed sensor motion vector against the commanded motor step directly measures **camera-to-motor housing twist** (`cam_motor_skew_deg`), cleanly decoupling it from **course plate yaw** (`plate_yaw_deg`).

### Global 4-Corner Plate Transform (`calibrate_from_fiducials`)
Over 4 refinement iterations, `EyeInHandKinematics` jointly refines isotropic pixel scale $k$ (`0.18..0.35 mm/px` sanity bounds) and fits the global motor-camera-to-plate transform:

$$\mathbf{P} = \mathbf{A}\,\mathbf{C} + \mathbf{t}$$

where $\mathbf{C} = (X_m, Y_m) + k\,R(\theta_{\text{cam,motor}})\,\mathbf{s}_{\text{px}}$ is the marker's motor-frame observation and $\mathbf{P}$ is its ground-truth coordinate from `corner_fiducials_by_id`:
- **3–4 markers detected:** Fits a 6-DOF least-squares affine matrix (`_fit_affine_2d`) if `_is_valid_plate_affine()` confirms $\det(A) > 0$, axis scales within `[0.992, 1.008]`, scale isotropy $\le 0.008$, and axis orthogonality within $\pm 2^\circ$. Otherwise falls back to a clamped Procrustes similarity fit (`scale ∈ [0.995, 1.005]`).
- **2 markers detected:** Closed-form 2D Procrustes similarity fit (`2_corner_similarity`).
- **1 marker detected:** Single-marker origin & skew calibration (`single_marker`).
- **0 markers detected:** `nominal_fallback` using calibrated CAD defaults.
- Reports per-corner, RMS, and max residuals (mm) into telemetry and run reports.

### Live Camera Z-Tilt Calibration (`calibrate_z_tilt`)
On real hardware, after measuring Markers `#1` and `#2` at $Z = 0\text{ mm}$, the gantry descends to $Z = 40.0\text{ mm}$ (`calibration_z_tilt_mm`) at each corner and re-captures the stationary marker.
- Perspective-scaled apparent displacement per mm of Z travel directly yields the optical-axis tilt vector $(t_x, t_y)$ in $\text{mm/mm}_Z$.
- Sanity guards require marker-to-marker agreement $\le 0.035\text{ mm/mm}_Z$, magnitude $|t_x|, |t_y| \le 0.12\text{ mm/mm}_Z$, and resulting offset shift $\le 8.0\text{ mm}$.
- When valid, the effective camera-to-gripper offset automatically shifts relative to nominal tilt:
  $$\Delta\text{offset}_{x,y} = -(t_{x,y} - t_{x,y,\text{nom}})\,(Z_{\text{cam,homed}} - Z_{\text{course\_elev}})$$

---

## 3. Classical HSV + Perceptual RGB Block Detection Pipeline

Block segmentation (`detect_blocks_hsv` → `_extract_hsv_detections`) runs after a $5 \times 5$ Gaussian blur (`cv2.GaussianBlur`) and optional $2\times$ downscale (`fast_downscale=True` during multi-color global scans; full $640 \times 480$ during single-color fine alignment).

### Stage 1: HSV Thresholds + Excess-RGB Perceptual Gates

To survive variable overhead/daylight illumination, MDF course shadows, and white aluminum pedestal glare without false positives, HSV masks are intersected (`bitwise_and`) with channel-difference gates in BGR space:

| Color | HSV Band 1 (`H: 0–179`, `S/V: 0–255`) | HSV Band 2 | Perceptual RGB Gate | Purpose of Gate |
| :--- | :--- | :--- | :--- | :--- |
| **Red** | `(0, 85, 42)` – `(10, 255, 255)` | `(138, 80, 40)` – `(179, 255, 255)` | Warm: `R - G >= 48`<br/>Crimson (`H >= 138`): `R - G >= 28` | Captures shadowed/glared red while rejecting brown MDF wood and warm shadows |
| **Green** | `(36, 55, 24)` – `(86, 255, 255)` | — | `G - R >= 8` **AND** `G - B >= 10` | Keeps 0 FP on dark white-pedestal corners and rejects cool daylight cyan glare |
| **Blue** | `(100, 108, 35)` – `(130, 255, 255)` | — | `B - R >= 20` **AND** `B - G >= 20` | Rejects pale blue reflections and cool cyan/gray pedestal shadows |
| **Yellow** | `(20, 110, 90)` – `(34, 255, 255)` | — | — | Optional 4th color band |

> [!NOTE]
> During standard `detect_blocks_hsv()` calls, `detect_aruco` defaults to `False` because black-and-white ArUco markers have near-zero saturation ($S \approx 0$) and are naturally rejected by HSV saturation thresholds—avoiding ~1.7 s of unnecessary ArUco + CLAHE CPU work per waypoint on the Pi Zero W.

### Stage 2: Morphology, Geometry Filters & Contour Purity Trimming

```mermaid
flowchart LR
    F["BGR Frame (640x480 or 320x240)"] --> B["GaussianBlur 5x5 + BGR2HSV"]
    B --> M["HSV inRange AND Perceptual RGB Gates"]
    M --> MO["MORPH_CLOSE (5x5 / 3x3) -> MORPH_OPEN (3x3)"]
    MO --> C["findContours (RETR_EXTERNAL)"]
    C --> G1["Area Filter (2200–35000 px²) & Border Margin Reject"]
    G1 --> T{"Oversized or Elongated vs expected_area?"}
    T -- "Yes" --> TR["_trim_oversized_contour (ROI Purity Percentiles 20..60%)"]
    T -- "No" --> G2
    TR --> G2["Aspect <= 1.80 & Solidity >= 0.60"]
    G2 --> O["minAreaRect -> Centroid (u, v) & Angle [0..180 deg)"]
```

- **Oversized Contour Purity Trimming (`_trim_oversized_contour`):** During Phase 5A fine alignment, the expected cube area $1.12 \cdot (20 \cdot \text{px/mm})^2$ is passed in. If a cube merges with a bright pedestal reflection or colored shadow (`area > 1.28 * expected` or `aspect > 1.28` with `area > 1.05 * expected`), the pipeline computes a per-pixel color purity score inside the contour's ROI, sweeps percentile thresholds `(20, 30, 40, 50, 60)`, and picks the squarest sub-contour (`aspect <= 1.35`, `solidity >= 0.65`) closest to expected area.
- **Border Exclusion:** Contours touching within `3 px` (`2 px` when downscaled) of any frame edge are discarded so partially cropped cubes at waypoint borders never pull cataloged centroids off-center.

---

## 4. Height-Aware Projection, Angle Symmetry & Mock Renderer

### Perspective & Z-Tilt Projection (`pixel_to_world_mm` / `world_to_pixel`)
Because camera height above the elevated course floor at $Z_{\text{down}} = 0$ is $H_0 = 135.4 - 6.35 = 129.05\text{ mm}$, observing a cube top face ($+20.0\text{ mm}$ on floor, or $+32.95\text{ mm}$ on the raised aluminum pedestal) changes apparent pixel scale by:

$$\text{height\_ratio} = \frac{\max(25.0,\; H_0 - Z_{\text{down}} - h_{\text{target}})}{\max(25.0,\; H_0 - Z_{\text{scan}})}$$

1. Effective pixel scale becomes $K_x' = K_x \cdot \text{height\_ratio}$, $K_y' = K_y \cdot \text{height\_ratio}$.
2. Sensor offsets $u' = -(u - c_x) K_x'$ and $v' = (v - c_y) K_y'$ are rotated by `cam_motor_skew_deg`.
3. Optical-axis Z-tilt drift $\Delta z_{\text{closer}} = (Z_{\text{down}} - Z_{\text{scan}}) + h_{\text{target}} + Z_{\text{elev}}$ subtracts $(t_x \Delta z_{\text{closer}},\; t_y \Delta z_{\text{closer}})$ before applying the global affine transform $\mathbf{P} = \mathbf{A}\mathbf{C} + \mathbf{t}$.
4. During scanning, any detection whose initial projection lands on the $76.2 \times 76.2\text{ mm}$ aluminum pedestal is automatically **re-projected once** with the pedestal's elevated top-face height (`32.95 mm`).

### Square Block Orientation & Servo Wraparound
- `compensate_block_angle()` converts raw image rectangle angle to plate frame: `(raw_angle - cam_skew_deg) % 180.0`.
- `merge_detection()` merges multi-view detections within `deduplication_radius_mm = 18.0 mm` using 90°-modulo angular averaging so a square cube viewed at `28°` and `118°` never averages to a bogus `73°` diagonal.
- `servo_angle_for_plate_angle()` folds plate orientation + plate yaw into `[0°, 89.0°)` for the symmetric square jaws, wrapping `>= 89.0°` cleanly to `0.0°` to prevent MG90S end-stop slam.

### Synthetic OpenCV Renderer (`--mock-hardware`)
In simulation mode, `_render_synthetic_frame()` renders a realistic top-down $640 \times 480$ BGR scene from the gantry's live camera pose using `world_to_pixel()`, including perspective-warped ArUco corner markers `#0–#3` with quiet zones, 20 mm grid lines, and height-scaled rotated blocks (`reset_simulated_course()` for 4-block quick runs; `reset_validation_course()` for the 10-cube validation set). This exercises the exact same ArUco, HSV, and affine calibration code paths as real hardware.

---

[← Previous: System Architecture](architecture.md) · [Back to README](../README.md) · [Next: State Machine & Planning →](state_machine_and_planning.md)
