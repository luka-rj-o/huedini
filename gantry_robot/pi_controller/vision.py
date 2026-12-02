"""
Classical Computer Vision Engine for the Raspberry Pi Zero W.
- Single-frame on-demand V4L2 capture (never runs background capture loops during motion)
- ArUco DICT_4X4_50 fiducial detection for Phase 2 Auto-Scale Calibration
- HSV thresholding, morphological cleanup, cv2.findContours(), and cv2.minAreaRect()
- Synthetic scene renderer for --mock-hardware mode so the full OpenCV pipeline
  can be verified on a laptop or headless Pi before physical camera mounting.
"""

from dataclasses import dataclass
import base64
import glob
import logging
import math
import os
import threading
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from .config import GantryConfig
from .kinematics import EyeInHandKinematics

logger = logging.getLogger("gantry.vision")


@dataclass
class DetectedBlock:
    """Block detection in image pixel coordinates."""
    color: str
    u_px: float
    v_px: float
    angle_deg: float
    area_px: float
    box_pts: np.ndarray

    @property
    def contour_area_px(self) -> float:
        """Alias for area_px to preserve backwards compatibility."""
        return self.area_px

    def to_dict(self) -> dict:
        return {
            "color": self.color,
            "u_px": round(self.u_px, 1),
            "v_px": round(self.v_px, 1),
            "angle_deg": round(self.angle_deg, 1),
            "area_px": round(self.area_px, 1),
        }


@dataclass
class SimulatedCourseBlock:
    """Ground-truth virtual 20x20 mm block used to render synthetic camera frames in mock mode."""
    id: int
    color: str
    x_mm: float
    y_mm: float
    angle_deg: float
    mass_g: float
    size_mm: float = 20.0
    picked: bool = False
    stack_level: int = 0


class VisionPipeline:
    """Classical OpenCV ArUco + HSV block detection pipeline."""

    def __init__(
        self,
        config: GantryConfig,
        kinematics: EyeInHandKinematics,
        mock_hardware: bool = False,
    ):
        self.config = config
        self.kinematics = kinematics
        self.mock_hardware = mock_hardware
        self._cap: Optional[cv2.VideoCapture] = None
        self._cam_lock = threading.RLock()
        self._active_video_idx: Optional[int] = None
        self._last_reopen_attempt_mono: float = 0.0
        self._reopen_cooldown_s: float = 2.0
        self.last_annotated_jpeg_b64: Optional[str] = None
        self.frame_seq: int = 0

        # Setup ArUco DICT_4X4_50 detector (compatible across OpenCV 4.5 - 4.10+)
        self._aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, "DetectorParameters"):
            self._aruco_params = cv2.aruco.DetectorParameters()
        else:
            self._aruco_params = cv2.aruco.DetectorParameters_create()
        if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
            self._aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._aruco_params.cornerRefinementWinSize = 5
            self._aruco_params.cornerRefinementMaxIterations = 30
            self._aruco_params.cornerRefinementMinAccuracy = 0.01

        # Pre-generate 15x15 mm ArUco markers for all configured corner fiducial IDs
        self._synthetic_markers: Dict[int, np.ndarray] = {
            int(mid): self._generate_aruco_patch(int(mid), side_px=60)
            for mid in self.config.corner_fiducials_by_id
        }
        self._synthetic_marker_img = self._synthetic_markers.get(
            self.config.aruco_marker_id,
            self._generate_aruco_patch(self.config.aruco_marker_id, side_px=60),
        )
        # Optional separate physical ground-truth kinematics for mock calibration tests
        self.mock_ground_truth_kinematics: Optional[EyeInHandKinematics] = None

        # Ground-truth blocks for --mock-hardware mode
        self.simulated_blocks: List[SimulatedCourseBlock] = []
        self.reset_simulated_course()

    def reset_simulated_course(self) -> None:
        """Populates 20x20 mm blocks across the 4 mass classes inside the reachable course."""
        self.simulated_blocks = [
            SimulatedCourseBlock(1, "red", 80.0, 75.0, 28.0, 21.6),    # Aluminum (~21.6 g)
            SimulatedCourseBlock(2, "green", 155.0, 82.0, 64.0, 9.75), # High infill (~9.75 g)
            SimulatedCourseBlock(3, "blue", 150.0, 125.0, 15.0, 7.05), # Med infill (~7.05 g)
            SimulatedCourseBlock(4, "red", 88.0, 122.0, 42.0, 2.46),   # Low infill (~2.46 g)
        ]

    def reset_validation_course(self) -> List[SimulatedCourseBlock]:
        """
        Populates the standard 10-cube validation set on the flat course floor:
          - 3 red plastic + 1 red aluminum (21.6 g)
          - 3 green plastic
          - 3 blue plastic
        Positions are well-spaced (>=42 mm) and clear of the raised aluminum pedestal.
        """
        self.simulated_blocks = [
            SimulatedCourseBlock(1, "red", 48.0, 32.0, 12.0, 2.46),
            SimulatedCourseBlock(2, "red", 100.0, 32.0, 35.0, 7.05),
            SimulatedCourseBlock(3, "red", 148.0, 32.0, 68.0, 21.6),   # Aluminum cube (painted red)
            SimulatedCourseBlock(4, "red", 48.0, 76.0, 52.0, 9.75),
            SimulatedCourseBlock(5, "green", 100.0, 76.0, 18.0, 2.46),
            SimulatedCourseBlock(6, "green", 148.0, 76.0, 74.0, 7.05),
            SimulatedCourseBlock(7, "green", 48.0, 120.0, 41.0, 9.75),
            SimulatedCourseBlock(8, "blue", 100.0, 120.0, 24.0, 2.46),
            SimulatedCourseBlock(9, "blue", 148.0, 120.0, 59.0, 7.05),
            SimulatedCourseBlock(10, "blue", 204.0, 120.0, 8.0, 9.75),
        ]
        return list(self.simulated_blocks)

    def _discover_uvc_indices(self) -> List[int]:
        """
        Discovers real UVC V4L2 video device indices via sysfs on Linux, skipping
        bcm2835/rpi-hevc codec/ISP nodes and prioritizing index=0 capture nodes.
        """
        discovered: List[Tuple[int, int, int]] = []
        sysfs_dir = "/sys/class/video4linux"
        if os.path.isdir(sysfs_dir):
            for entry in glob.glob(os.path.join(sysfs_dir, "video*")):
                base = os.path.basename(entry)
                suffix = base[5:]
                if not suffix.isdigit():
                    continue
                num = int(suffix)
                dev_name = ""
                idx_str = ""
                try:
                    with open(os.path.join(entry, "name"), "r", encoding="utf-8", errors="ignore") as f:
                        dev_name = f.read().strip()
                except OSError:
                    pass
                try:
                    with open(os.path.join(entry, "index"), "r", encoding="utf-8", errors="ignore") as f:
                        idx_str = f.read().strip()
                except OSError:
                    pass
                low_name = dev_name.lower()
                if "bcm2835" in low_name or "rpi-hevc" in low_name:
                    continue
                discovered.append(
                    (
                        0 if idx_str == "0" else 1,
                        0 if num == self.config.camera_index else 1,
                        num,
                    )
                )
            discovered.sort()

        indices: List[int] = [num for _, _, num in discovered]
        for fallback in (self.config.camera_index, 0, 1, 2, 3, 4):
            if fallback not in indices:
                indices.append(fallback)
        return indices

    def _close_camera_locked(self) -> None:
        """Releases any open V4L2 capture handle (caller must hold self._cam_lock)."""
        if self._cap is not None:
            try:
                self._cap.release()
            finally:
                self._cap = None
                self._active_video_idx = None

    def _open_camera_locked(self) -> None:
        """Releases any stale fd and opens the first working UVC camera (caller must hold self._cam_lock)."""
        self._close_camera_locked()
        indices = self._discover_uvc_indices()

        opened_idx: Optional[int] = None
        for idx in indices:
            logger.info("Attempting to open UVC camera index %d...", idx)
            cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap.release()
                cap = cv2.VideoCapture(idx)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.config.frame_width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.config.frame_height)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                ret, frame = cap.read()
                if ret and frame is not None:
                    self._cap = cap
                    self._active_video_idx = idx
                    opened_idx = idx
                    logger.info("Successfully opened UVC camera at /dev/video%d", idx)
                    break
                cap.release()

        if self._cap is None or not self._cap.isOpened() or opened_idx is None:
            raise RuntimeError(f"Could not open any UVC camera (tried indices {indices})")

        # Disable backlight compensation, 50/60 Hz beat flicker, and dynamic framerate jumps
        try:
            import subprocess
            for ctrl in (
                "backlight_compensation=0",
                "power_line_frequency=2",
                "exposure_dynamic_framerate=0",
            ):
                subprocess.run(
                    ["v4l2-ctl", "-d", f"/dev/video{opened_idx}", "-c", ctrl],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=1.0,
                )
        except Exception:
            pass

    def open_camera(self) -> None:
        if self.mock_hardware:
            logger.info("VisionPipeline initialized in --mock-hardware mode (synthetic OpenCV renderer).")
            return
        with self._cam_lock:
            self._open_camera_locked()

    def close_camera(self) -> None:
        with self._cam_lock:
            self._close_camera_locked()

    def capture_stationary_frame(
        self,
        camera_x_mm: float,
        camera_y_mm: float,
        camera_z_mm: float,
        settle_s: Optional[float] = None,
    ) -> np.ndarray:
        """
        Stop-and-Capture Rule:
        Captures a single static frame ONLY after the gantry has come to a complete
        mechanical stop. Flushes queued V4L2 frames so no motion-blurred buffer is read.
        Auto-recovers if the UVC camera disconnected and re-enumerated on a new /dev/videoN node.
        """
        if self.mock_hardware:
            return self._render_synthetic_frame(camera_x_mm, camera_y_mm, camera_z_mm)

        with self._cam_lock:
            # Let gantry vibrations settle before capturing to prevent motion blur
            eff_settle = max(
                0.0,
                float(getattr(self.config, "scan_settle_s", 0.35))
                if settle_s is None
                else float(settle_s),
            )
            if eff_settle > 0.0:
                time.sleep(eff_settle)

            backoffs = (0.6, 1.4)
            total_attempts = len(backoffs) + 1
            for attempt in range(total_attempts):
                if self._cap is None or not self._cap.isOpened():
                    try:
                        self._open_camera_locked()
                    except Exception as exc:
                        logger.warning(
                            "Stationary UVC reopen failed (attempt %d/%d): %s",
                            attempt + 1,
                            total_attempts,
                            exc,
                        )
                        if attempt < len(backoffs):
                            time.sleep(backoffs[attempt])
                            continue
                        break

                assert self._cap is not None
                # Flush stale frames from V4L2 ring buffer
                grab_ok = True
                for _ in range(3):
                    if not self._cap.grab():
                        grab_ok = False
                        break
                ok, frame = self._cap.read() if grab_ok else (False, None)
                if ok and frame is not None:
                    return frame

                dev_label = (
                    f"/dev/video{self._active_video_idx}"
                    if self._active_video_idx is not None
                    else "unknown device"
                )
                logger.warning(
                    "Stationary UVC capture failed on %s (attempt %d/%d); releasing stale handle.",
                    dev_label,
                    attempt + 1,
                    total_attempts,
                )
                self._close_camera_locked()
                if attempt < len(backoffs):
                    time.sleep(backoffs[attempt])

            raise RuntimeError("Failed to capture stationary frame from UVC camera.")

    def capture_live_frame(
        self,
        camera_x_mm: Optional[float] = None,
        camera_y_mm: Optional[float] = None,
        camera_z_mm: Optional[float] = None,
    ) -> Optional[np.ndarray]:
        """
        Fast non-blocking grab for semi-live streaming.
        Flushes stale buffer so the preview is fresh without lag, and releases/reopens
        if the underlying UVC node disconnected and re-enumerated.
        """
        if self.mock_hardware:
            cx = camera_x_mm if camera_x_mm is not None else self.config.cam_homed_plate_xyz[0]
            cy = camera_y_mm if camera_y_mm is not None else self.config.cam_homed_plate_xyz[1]
            cz = camera_z_mm if camera_z_mm is not None else self.config.cam_homed_plate_xyz[2]
            return self._render_synthetic_frame(cx, cy, cz)

        with self._cam_lock:
            if self._cap is None or not self._cap.isOpened():
                now_mono = time.monotonic()
                if now_mono - self._last_reopen_attempt_mono >= self._reopen_cooldown_s:
                    self._last_reopen_attempt_mono = now_mono
                    try:
                        self._open_camera_locked()
                    except Exception:
                        return None
                else:
                    return None

            if self._cap is None or not self._cap.isOpened():
                return None

            # Fast grab to discard any stale buffer frame
            grab_ok = self._cap.grab()
            ok, frame = self._cap.read() if grab_ok else (False, None)
            if ok and frame is not None:
                return frame

            dev_str = str(self._active_video_idx) if self._active_video_idx is not None else "?"
            logger.warning(
                "Live UVC capture failed on /dev/video%s; releasing stale handle for reconnect.",
                dev_str,
            )
            self._close_camera_locked()
            now_mono = time.monotonic()
            if now_mono - self._last_reopen_attempt_mono >= self._reopen_cooldown_s:
                self._last_reopen_attempt_mono = now_mono
                try:
                    self._open_camera_locked()
                except Exception:
                    pass
            return None

    def encode_fast_preview(self, frame: np.ndarray) -> None:
        """
        Lightweight fast preview encoding for live streaming in IDLE/manual mode.
        Draws the optical center crosshair in-place and compresses to JPEG without
        running heavy HSV morphology/ArUco loops or copying the 921 KB frame buffer.
        """
        h, w = frame.shape[:2]
        cx_img, cy_img = w // 2, h // 2
        cv2.line(frame, (cx_img - 20, cy_img), (cx_img + 20, cy_img), (200, 200, 200), 1)
        cv2.line(frame, (cx_img, cy_img - 20), (cx_img, cy_img + 20), (200, 200, 200), 1)
        cv2.circle(frame, (cx_img, cy_img), 3, (255, 255, 255), -1)

        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 52])
        if ok:
            self.last_annotated_jpeg_b64 = base64.b64encode(buf).decode("ascii")
            self.frame_seq += 1

    @staticmethod
    def _marker_angle_deg(pts: np.ndarray) -> float:
        """Computes subpixel marker orientation by averaging all 4 orthogonal ArUco edges."""
        vx = (
            float(pts[1, 0] - pts[0, 0])
            + float(pts[2, 1] - pts[1, 1])
            - float(pts[3, 0] - pts[2, 0])
            - float(pts[0, 1] - pts[3, 1])
        )
        vy = (
            float(pts[1, 1] - pts[0, 1])
            - float(pts[2, 0] - pts[1, 0])
            - float(pts[3, 1] - pts[2, 1])
            + float(pts[0, 0] - pts[3, 0])
        )
        return math.degrees(math.atan2(vy, vx))

    def _detect_raw_aruco(
        self, frame: np.ndarray
    ) -> Tuple[tuple, Optional[np.ndarray]]:
        """Detects DICT_4X4_50 markers in grayscale, falling back to CLAHE contrast boost in shadow."""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if hasattr(cv2.aruco, "ArucoDetector"):
            detector = cv2.aruco.ArucoDetector(self._aruco_dict, self._aruco_params)
            corners, ids, _ = detector.detectMarkers(gray)
            if ids is None or len(ids) == 0:
                enhanced = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8)).apply(gray)
                corners, ids, _ = detector.detectMarkers(enhanced)
            return corners, ids

        corners, ids, _ = cv2.aruco.detectMarkers(
            gray, self._aruco_dict, parameters=self._aruco_params
        )
        if ids is None or len(ids) == 0:
            enhanced = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8)).apply(gray)
            corners, ids, _ = cv2.aruco.detectMarkers(
                enhanced, self._aruco_dict, parameters=self._aruco_params
            )
        return corners, ids

    def _detect_aruco_markers_and_mask(
        self, frame: np.ndarray
    ) -> Tuple[tuple, Optional[np.ndarray], np.ndarray]:
        """Detects DICT_4X4_50 markers and builds an expanded binary exclusion mask."""
        h, w = frame.shape[:2]
        corners, ids = self._detect_raw_aruco(frame)

        exclusion_mask = np.zeros((h, w), dtype=np.uint8)
        if ids is not None and len(ids) > 0:
            for c in corners:
                pts = c[0]
                center = pts.mean(axis=0)
                expanded = center + 1.5 * (pts - center)
                cv2.fillPoly(exclusion_mask, [np.int32(expanded)], 255)
        return corners, ids, exclusion_mask

    @staticmethod
    def _trim_oversized_contour(
        color_name: str,
        cnt: np.ndarray,
        area: float,
        rect: Tuple[Tuple[float, float], Tuple[float, float], float],
        blurred: np.ndarray,
        hsv: np.ndarray,
        expected_area_src: float,
    ) -> Tuple[np.ndarray, float, Tuple[Tuple[float, float], Tuple[float, float], float]]:
        """
        Refines an oversized or elongated contour (e.g. a cube merged with a bright
        pedestal reflection/shadow) by scoring color purity inside its ROI and selecting
        the squarest sub-contour near `expected_area_src`.
        """
        bx, by, bw, bh = cv2.boundingRect(cnt)
        if bw < 6 or bh < 6:
            return cnt, area, rect

        roi_bgr = blurred[by : by + bh, bx : bx + bw]
        roi_hsv = hsv[by : by + bh, bx : bx + bw]
        local_mask = np.zeros((bh, bw), dtype=np.uint8)
        cv2.drawContours(local_mask, [cnt - np.array([[[bx, by]]], dtype=cnt.dtype)], 0, 255, -1)

        B = roi_bgr[:, :, 0].astype(np.float32)
        G = roi_bgr[:, :, 1].astype(np.float32)
        R = roi_bgr[:, :, 2].astype(np.float32)
        S = roi_hsv[:, :, 1].astype(np.float32)
        V = roi_hsv[:, :, 2].astype(np.float32)

        if color_name == "blue":
            purity = 0.5 * S + 1.5 * np.minimum(np.maximum(0.0, B - R), np.maximum(0.0, B - G)) - 0.5 * np.maximum(0.0, V - 140.0)
        elif color_name == "red":
            purity = 0.5 * S + 1.5 * np.maximum(0.0, R - G)
        elif color_name == "green":
            purity = 0.5 * S + 1.5 * np.minimum(np.maximum(0.0, G - R), np.maximum(0.0, G - B))
        else:
            return cnt, area, rect

        inside = local_mask > 0
        vals = purity[inside]
        if vals.size < 25:
            return cnt, area, rect

        (_, _), (raw_rw, raw_rh), _ = rect
        raw_aspect = max(raw_rw, raw_rh) / max(1e-3, min(raw_rw, raw_rh))
        raw_score = abs(area - expected_area_src) / max(1.0, expected_area_src) + 0.6 * (raw_aspect - 1.0)

        best_score = raw_score
        best_res = None
        k_sub_open = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        min_sub = 0.65 * expected_area_src
        max_sub = 1.25 * expected_area_src

        for pct in (20, 30, 40, 50, 60):
            thresh = float(np.percentile(vals, pct))
            sub_mask = np.where(inside & (purity >= thresh), np.uint8(255), np.uint8(0))
            sub_mask = cv2.morphologyEx(sub_mask, cv2.MORPH_OPEN, k_sub_open)
            sub_cnts, _ = cv2.findContours(sub_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not sub_cnts:
                continue
            c_sub = max(sub_cnts, key=cv2.contourArea)
            a_sub = float(cv2.contourArea(c_sub))
            if not (min_sub <= a_sub <= max_sub):
                continue
            r_sub = cv2.minAreaRect(c_sub)
            (su, sv), (srw, srh), sang = r_sub
            asp_sub = max(srw, srh) / max(1e-3, min(srw, srh))
            sol_sub = a_sub / max(1e-3, srw * srh)
            if asp_sub > 1.35 or sol_sub < 0.65:
                continue
            score = abs(a_sub - expected_area_src) / max(1.0, expected_area_src) + 0.6 * (asp_sub - 1.0)
            if score < best_score:
                best_score = score
                shifted_cnt = c_sub + np.array([[[bx, by]]], dtype=c_sub.dtype)
                shifted_rect = ((su + bx, sv + by), (srw, srh), sang)
                best_res = (shifted_cnt, a_sub, shifted_rect)

        return best_res if best_res is not None else (cnt, area, rect)

    def _extract_hsv_detections(
        self,
        frame: np.ndarray,
        exclusion_mask: Optional[np.ndarray] = None,
        target_color: Optional[str] = None,
        fast_downscale: bool = False,
        expected_area_px: Optional[float] = None,
    ) -> List[DetectedBlock]:
        """Runs HSV thresholding + contour geometry filtering, optionally downscaled or filtered to one color."""
        src = frame
        coord_scale = 1.0
        area_scale = 1.0
        k_close_size = 5
        border_margin = 3

        if fast_downscale and frame.shape[1] >= 600:
            src = cv2.resize(frame, (0, 0), fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
            coord_scale = 2.0
            area_scale = 0.25
            k_close_size = 3
            border_margin = 2

        h, w = src.shape[:2]
        blurred = cv2.GaussianBlur(src, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        detections: List[DetectedBlock] = []
        k_close = cv2.getStructuringElement(cv2.MORPH_RECT, (k_close_size, k_close_size))
        k_open = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))

        inv_exclusion = None
        if exclusion_mask is not None and np.any(exclusion_mask):
            excl = (
                cv2.resize(exclusion_mask, (w, h), interpolation=cv2.INTER_NEAREST)
                if coord_scale != 1.0
                else exclusion_mask
            )
            inv_exclusion = cv2.bitwise_not(excl)

        min_area = float(self.config.min_contour_area_px) * area_scale
        max_area = float(self.config.max_contour_area_px) * area_scale
        expected_area_src = (
            float(expected_area_px) * area_scale if expected_area_px is not None else None
        )

        if target_color and target_color in self.config.hsv_ranges:
            color_items = [(target_color, self.config.hsv_ranges[target_color])]
        else:
            color_items = list(self.config.hsv_ranges.items())

        rg_gate_warm = None
        rg_gate_crimson = None
        rg_warm_min = int(getattr(self.config, "red_min_rg_diff", 48))
        rg_crimson_min = int(getattr(self.config, "red_crimson_min_rg_diff", 28))
        if (rg_warm_min > 0 or rg_crimson_min > 0) and any(cname == "red" for cname, _ in color_items):
            rg_diff = cv2.subtract(blurred[:, :, 2], blurred[:, :, 1])
            if rg_warm_min > 0:
                _, rg_gate_warm = cv2.threshold(rg_diff, rg_warm_min - 1, 255, cv2.THRESH_BINARY)
            if rg_crimson_min > 0:
                _, rg_gate_crimson = cv2.threshold(rg_diff, rg_crimson_min - 1, 255, cv2.THRESH_BINARY)

        green_gate = None
        gr_min = int(getattr(self.config, "green_min_gr_diff", 8))
        gb_min = int(getattr(self.config, "green_min_gb_diff", 10))
        if (gr_min > 0 or gb_min > 0) and any(cname == "green" for cname, _ in color_items):
            if gr_min > 0:
                gr_diff = cv2.subtract(blurred[:, :, 1], blurred[:, :, 2])
                _, green_gate = cv2.threshold(gr_diff, gr_min - 1, 255, cv2.THRESH_BINARY)
            if gb_min > 0:
                gb_diff = cv2.subtract(blurred[:, :, 1], blurred[:, :, 0])
                _, gb_thresh = cv2.threshold(gb_diff, gb_min - 1, 255, cv2.THRESH_BINARY)
                green_gate = gb_thresh if green_gate is None else cv2.bitwise_and(green_gate, gb_thresh)

        blue_gate = None
        br_min = int(getattr(self.config, "blue_min_br_diff", 20))
        bg_min = int(getattr(self.config, "blue_min_bg_diff", 20))
        if (br_min > 0 or bg_min > 0) and any(cname == "blue" for cname, _ in color_items):
            if br_min > 0:
                br_diff = cv2.subtract(blurred[:, :, 0], blurred[:, :, 2])
                _, blue_gate = cv2.threshold(br_diff, br_min - 1, 255, cv2.THRESH_BINARY)
            if bg_min > 0:
                bg_diff = cv2.subtract(blurred[:, :, 0], blurred[:, :, 1])
                _, bg_thresh = cv2.threshold(bg_diff, bg_min - 1, 255, cv2.THRESH_BINARY)
                blue_gate = bg_thresh if blue_gate is None else cv2.bitwise_and(blue_gate, bg_thresh)

        for color_name, hsv_cfg in color_items:
            mask = cv2.inRange(
                hsv,
                np.array(hsv_cfg.lower1, dtype=np.uint8),
                np.array(hsv_cfg.upper1, dtype=np.uint8),
            )
            if color_name == "red" and rg_gate_warm is not None:
                mask = cv2.bitwise_and(mask, rg_gate_warm)
            elif color_name == "green" and green_gate is not None:
                mask = cv2.bitwise_and(mask, green_gate)
            elif color_name == "blue" and blue_gate is not None:
                mask = cv2.bitwise_and(mask, blue_gate)
            if hsv_cfg.lower2 is not None and hsv_cfg.upper2 is not None:
                mask2 = cv2.inRange(
                    hsv,
                    np.array(hsv_cfg.lower2, dtype=np.uint8),
                    np.array(hsv_cfg.upper2, dtype=np.uint8),
                )
                if color_name == "red" and rg_gate_crimson is not None:
                    mask2 = cv2.bitwise_and(mask2, rg_gate_crimson)
                mask = cv2.bitwise_or(mask, mask2)

            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)
            if inv_exclusion is not None:
                mask = cv2.bitwise_and(mask, inv_exclusion)

            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            for cnt in contours:
                area = float(cv2.contourArea(cnt))
                if not (min_area <= area <= max_area):
                    continue

                bx, by, bw, bh = cv2.boundingRect(cnt)
                if (
                    bx <= border_margin
                    or by <= border_margin
                    or bx + bw >= w - border_margin
                    or by + bh >= h - border_margin
                ):
                    continue

                rect = cv2.minAreaRect(cnt)
                (u_px, v_px), (rw, rh), angle = rect
                aspect = max(rw, rh) / max(1e-3, min(rw, rh))

                if (
                    expected_area_src is not None
                    and expected_area_src > 1.0
                    and (
                        area > 1.28 * expected_area_src
                        or (aspect > 1.28 and area > 1.05 * expected_area_src)
                    )
                ):
                    cnt, area, rect = self._trim_oversized_contour(
                        color_name, cnt, area, rect, blurred, hsv, expected_area_src
                    )
                    (u_px, v_px), (rw, rh), angle = rect
                    aspect = max(rw, rh) / max(1e-3, min(rw, rh))

                if aspect > 1.80:
                    continue

                solidity = area / max(1e-3, (rw * rh))
                if solidity < 0.60:
                    continue

                if rw < rh:
                    angle = angle + 90.0
                angle_deg = round(float(angle % 180.0), 1)
                box_pts = cv2.boxPoints(rect)
                if coord_scale != 1.0:
                    box_pts = box_pts * coord_scale
                    u_px *= coord_scale
                    v_px *= coord_scale
                    area /= area_scale
                box_int = np.int32(np.round(box_pts))

                detections.append(
                    DetectedBlock(
                        color=color_name,
                        u_px=float(u_px),
                        v_px=float(v_px),
                        angle_deg=angle_deg,
                        area_px=area,
                        box_pts=box_int,
                    )
                )
        return detections

    def process_live_frame(
        self, frame: np.ndarray
    ) -> Tuple[List[dict], List[DetectedBlock]]:
        """
        Processes a live video frame by simultaneously detecting all ArUco fiducials
        and HSV color blocks, rendering high-visibility angle vectors, centroids,
        and HUD overlays, and encoding the preview for the dashboard.
        """
        annotated = frame.copy()
        h, w = frame.shape[:2]

        # 1. Optical center crosshair with tick marks at center (w//2, h//2)
        cx_img, cy_img = w // 2, h // 2
        cv2.line(annotated, (cx_img - 20, cy_img), (cx_img + 20, cy_img), (200, 200, 200), 1)
        cv2.line(annotated, (cx_img, cy_img - 20), (cx_img, cy_img + 20), (200, 200, 200), 1)
        cv2.circle(annotated, (cx_img, cy_img), 3, (255, 255, 255), -1)

        # 2. Detect all standard ArUco Fiducials (DICT_4X4_50) and exclusion mask
        corners, ids, aruco_exclusion_mask = self._detect_aruco_markers_and_mask(frame)
        detected_fiducials: List[dict] = []

        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
            for marker_corners, marker_id in zip(corners, ids.flatten()):
                m_id = int(marker_id)
                pts = marker_corners[0]
                u_px = float(np.mean(pts[:, 0]))
                v_px = float(np.mean(pts[:, 1]))
                angle_deg = round(self._marker_angle_deg(pts), 1)
                detected_fiducials.append({
                    "id": m_id,
                    "u_px": round(u_px, 1),
                    "v_px": round(v_px, 1),
                    "angle_deg": angle_deg,
                })
                rad = math.radians(angle_deg)
                arrow_len = 35
                ax = int(u_px + arrow_len * math.cos(rad))
                ay = int(v_px + arrow_len * math.sin(rad))
                cv2.arrowedLine(annotated, (int(u_px), int(v_px)), (ax, ay), (255, 128, 0), 2, tipLength=0.25)
                cv2.circle(annotated, (int(u_px), int(v_px)), 5, (0, 255, 0), -1)

                lbl = f"ARUCO #{m_id} {angle_deg:+.1f}deg"
                (lw, lh), _ = cv2.getTextSize(lbl, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
                lx, ly = max(5, int(u_px) - lw // 2), max(lh + 5, int(v_px) - 20)
                cv2.rectangle(annotated, (lx - 2, ly - lh - 2), (lx + lw + 2, ly + 4), (0, 0, 0), -1)
                cv2.putText(annotated, lbl, (lx, ly), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)

        # 3. Detect all HSV Color Blocks (excluding ArUco fiducial regions)
        color_bgr_map = {
            "red": (0, 0, 255),
            "green": (0, 255, 0),
            "blue": (255, 120, 0),
            "yellow": (0, 230, 255),
            "white": (255, 255, 255),
        }

        detected_blocks = self._extract_hsv_detections(frame, aruco_exclusion_mask)
        for det in detected_blocks:
            bgr = color_bgr_map.get(det.color, (255, 255, 255))
            cv2.drawContours(annotated, [det.box_pts], 0, bgr, 2)
            cv2.circle(annotated, (int(det.u_px), int(det.v_px)), 4, (255, 255, 255), -1)

            rad = math.radians(det.angle_deg)
            arrow_len = 30
            ax = int(det.u_px + arrow_len * math.cos(rad))
            ay = int(det.v_px + arrow_len * math.sin(rad))
            cv2.arrowedLine(annotated, (int(det.u_px), int(det.v_px)), (ax, ay), (0, 255, 0), 2, tipLength=0.3)

            lbl = f"{det.color.upper()} {det.angle_deg:.1f}deg"
            (lw, lh), _ = cv2.getTextSize(lbl, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            lx, ly = max(5, int(det.u_px) - lw // 2), max(lh + 5, int(det.v_px) - 14)
            cv2.rectangle(annotated, (lx - 2, ly - lh - 2), (lx + lw + 2, ly + 4), (0, 0, 0), -1)
            cv2.putText(annotated, lbl, (lx, ly), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)

        # 4. Top HUD Header Banner
        hud_text = f"LIVE CAM (~3 FPS) | Fiducials: {len(detected_fiducials)} | Blocks: {len(detected_blocks)}"
        cv2.rectangle(annotated, (0, 0), (w, 24), (20, 25, 35), -1)
        cv2.circle(annotated, (12, 12), 5, (0, 255, 0), -1)
        cv2.putText(annotated, hud_text, (26, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 240, 240), 1, cv2.LINE_AA)

        # 5. JPEG encode at quality 70 for responsive network transmission
        ok, buf = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if ok:
            self.last_annotated_jpeg_b64 = base64.b64encode(buf.tobytes()).decode("ascii")
            self.frame_seq += 1

        return detected_fiducials, detected_blocks

    def detect_all_aruco_fiducials(
        self, frame: np.ndarray
    ) -> List[Tuple[int, float, float, float]]:
        """
        Detects all DICT_4X4_50 ArUco markers in `frame` and returns a list of
        (marker_id, center_u_px, center_v_px, angle_deg), sorted closest to center first.
        """
        corners, ids = self._detect_raw_aruco(frame)

        annotated = frame.copy()
        results: List[Tuple[float, int, float, float, float]] = []
        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
            cx, cy = self.config.frame_width / 2.0, self.config.frame_height / 2.0
            for marker_corners, marker_id in zip(corners, ids.flatten()):
                m_id = int(marker_id)
                pts = marker_corners[0]
                u_px = float(np.mean(pts[:, 0]))
                v_px = float(np.mean(pts[:, 1]))
                angle_deg = self._marker_angle_deg(pts)
                dist_center = (u_px - cx) ** 2 + (v_px - cy) ** 2
                results.append((dist_center, m_id, u_px, v_px, angle_deg))
                cv2.circle(annotated, (int(u_px), int(v_px)), 6, (0, 255, 0), -1)

        if results:
            results.sort(key=lambda c: c[0])
            summary = ", ".join(f"#{r[1]}({r[2]:.0f},{r[3]:.0f})" for r in results)
            self._encode_annotated_preview(annotated, f"ArUco: {summary}")
        else:
            self._encode_annotated_preview(annotated, "ArUco search: no marker in view")

        return [(r[1], r[2], r[3], r[4]) for r in results]

    def capture_averaged_aruco_fiducials(
        self,
        camera_x_mm: float,
        camera_y_mm: float,
        camera_z_mm: float,
        num_frames: int = 5,
        settle_s: Optional[float] = None,
    ) -> List[Tuple[int, float, float, float]]:
        """
        Captures `num_frames` stationary frames and returns median (u_px, v_px) and circular-mean
        angle per detected ArUco marker to suppress subpixel/vibration jitter during Phase 2.
        """
        if self.mock_hardware or int(num_frames) <= 1:
            frame = self.capture_stationary_frame(
                camera_x_mm, camera_y_mm, camera_z_mm, settle_s=settle_s
            )
            return self.detect_all_aruco_fiducials(frame)

        frame0 = self.capture_stationary_frame(
            camera_x_mm, camera_y_mm, camera_z_mm, settle_s=settle_s
        )
        corners0, ids0 = self._detect_raw_aruco(frame0)
        if ids0 is None or len(ids0) == 0:
            frame0 = self.capture_stationary_frame(
                camera_x_mm, camera_y_mm, camera_z_mm, settle_s=0.15
            )
            corners0, ids0 = self._detect_raw_aruco(frame0)
            if ids0 is None or len(ids0) == 0:
                self._encode_annotated_preview(frame0.copy(), "ArUco search: no marker in view")
                return []

        h, w = frame0.shape[:2]
        pad = 45
        samples: Dict[int, List[Tuple[float, float, float]]] = {}
        rois: Dict[int, Tuple[int, int, int, int]] = {}
        for marker_corners, marker_id in zip(corners0, ids0.flatten()):
            m_id = int(marker_id)
            pts = marker_corners[0]
            u_px = float(np.mean(pts[:, 0]))
            v_px = float(np.mean(pts[:, 1]))
            ang = self._marker_angle_deg(pts)
            samples.setdefault(m_id, []).append((u_px, v_px, ang))
            if m_id not in rois:
                rx0 = max(0, int(math.floor(float(np.min(pts[:, 0])))) - pad)
                ry0 = max(0, int(math.floor(float(np.min(pts[:, 1])))) - pad)
                rx1 = min(w, int(math.ceil(float(np.max(pts[:, 0])))) + pad)
                ry1 = min(h, int(math.ceil(float(np.max(pts[:, 1])))) + pad)
                rois[m_id] = (rx0, ry0, rx1, ry1)

        for _ in range(max(0, int(num_frames) - 1)):
            with self._cam_lock:
                if self._cap is None or not self._cap.isOpened():
                    break
                grab_ok = self._cap.grab()
                ok, frame_k = self._cap.read() if grab_ok else (False, None)
            if not ok or frame_k is None:
                continue

            for m_id, (rx0, ry0, rx1, ry1) in rois.items():
                if rx1 - rx0 < 24 or ry1 - ry0 < 24:
                    continue
                rcorners, rids = self._detect_raw_aruco(frame_k[ry0:ry1, rx0:rx1])
                if rids is None or len(rids) == 0:
                    continue
                for rc, rid in zip(rcorners, rids.flatten()):
                    if int(rid) == m_id:
                        pts_k = rc[0].astype(float).copy()
                        pts_k[:, 0] += rx0
                        pts_k[:, 1] += ry0
                        u_k = float(np.mean(pts_k[:, 0]))
                        v_k = float(np.mean(pts_k[:, 1]))
                        ang_k = self._marker_angle_deg(pts_k)
                        samples[m_id].append((u_k, v_k, ang_k))
                        break

        cx, cy = self.config.frame_width / 2.0, self.config.frame_height / 2.0
        annotated = frame0.copy()
        cv2.aruco.drawDetectedMarkers(annotated, corners0, ids0)
        results: List[Tuple[float, int, float, float, float]] = []
        for m_id, pts_list in samples.items():
            u_med = float(np.median([p[0] for p in pts_list]))
            v_med = float(np.median([p[1] for p in pts_list]))
            sin_sum = sum(math.sin(math.radians(p[2])) for p in pts_list)
            cos_sum = sum(math.cos(math.radians(p[2])) for p in pts_list)
            ang_mean = math.degrees(math.atan2(sin_sum, cos_sum))
            dist_center = (u_med - cx) ** 2 + (v_med - cy) ** 2
            results.append((dist_center, m_id, u_med, v_med, ang_mean))
            cv2.circle(annotated, (int(u_med), int(v_med)), 6, (0, 255, 0), -1)

        results.sort(key=lambda c: c[0])
        summary = ", ".join(f"#{r[1]}({r[2]:.0f},{r[3]:.0f})" for r in results)
        self._encode_annotated_preview(annotated, f"ArUco (med/{int(num_frames)}f): {summary}")
        return [(r[1], r[2], r[3], r[4]) for r in results]

    def detect_aruco_fiducial(
        self, frame: np.ndarray, target_id: Optional[int] = None
    ) -> Optional[Tuple[int, float, float, float]]:
        """
        Detects an ArUco calibration marker (DICT_4X4_50).
        If target_id is specified, looks for that specific marker ID.
        If target_id is None, detects any corner fiducial from config (defaulting to
        the marker closest to image center) and returns (marker_id, center_u_px, center_v_px, angle_deg).
        """
        all_markers = self.detect_all_aruco_fiducials(frame)
        for m_id, u_px, v_px, angle_deg in all_markers:
            if target_id is None or m_id == int(target_id):
                return m_id, u_px, v_px, angle_deg
        return None

    def detect_blocks_hsv(
        self,
        frame: np.ndarray,
        target_color: Optional[str] = None,
        detect_aruco: bool = False,
        fast_downscale: Optional[bool] = None,
        expected_area_px: Optional[float] = None,
    ) -> List[DetectedBlock]:
        """
        Classical HSV color space thresholding + cv2.findContours() + cv2.minAreaRect()
        to extract block centroids (u, v) and rotation angles (theta).
        Skips ArUco+CLAHE by default because B&W fiducials have S~0 and cost ~1.7s on Pi Zero W.
        """
        annotated = frame.copy()
        color_bgr_map = {
            "red": (0, 0, 255),
            "green": (0, 255, 0),
            "blue": (255, 120, 0),
            "yellow": (0, 230, 255),
            "white": (255, 255, 255),
        }

        h, w = frame.shape[:2]
        cv2.drawMarker(
            annotated, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1
        )

        aruco_exclusion_mask = None
        if detect_aruco:
            _, _, aruco_exclusion_mask = self._detect_aruco_markers_and_mask(frame)
        use_downscale = (target_color is None) if fast_downscale is None else bool(fast_downscale)
        detections = self._extract_hsv_detections(
            frame,
            exclusion_mask=aruco_exclusion_mask,
            target_color=target_color,
            fast_downscale=use_downscale,
            expected_area_px=expected_area_px,
        )

        for det in detections:
            bgr = color_bgr_map.get(det.color, (255, 255, 255))
            cv2.drawContours(annotated, [det.box_pts], 0, bgr, 2)
            cv2.circle(annotated, (int(det.u_px), int(det.v_px)), 4, (255, 255, 255), -1)

            lbl = f"{det.color.upper()} {det.angle_deg:.0f}deg"
            (lw, lh), _ = cv2.getTextSize(lbl, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            lx, ly = max(5, int(det.u_px) - lw // 2), max(lh + 5, int(det.v_px) - 14)
            cv2.rectangle(annotated, (lx - 2, ly - lh - 2), (lx + lw + 2, ly + 4), (0, 0, 0), -1)
            cv2.putText(
                annotated,
                lbl,
                (lx, ly),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

        self._encode_annotated_preview(annotated, f"HSV detections: {len(detections)}")
        return detections

    def _encode_annotated_preview(self, img: np.ndarray, label: str) -> None:
        cv2.putText(
            img,
            label,
            (10, 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 255),
            1,
            cv2.LINE_AA,
        )
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        if ok:
            self.last_annotated_jpeg_b64 = base64.b64encode(buf.tobytes()).decode("ascii")
            self.frame_seq += 1

    # ------------------------------------------------------------------
    # Synthetic Camera Frame Renderer (--mock-hardware)
    # ------------------------------------------------------------------
    def _generate_aruco_patch(self, marker_id: int, side_px: int = 80) -> np.ndarray:
        if hasattr(cv2.aruco, "generateImageMarker"):
            patch = cv2.aruco.generateImageMarker(self._aruco_dict, marker_id, side_px)
        else:
            patch = np.zeros((side_px, side_px), dtype=np.uint8)
            cv2.aruco.drawMarker(self._aruco_dict, marker_id, side_px, patch, 1)
        # Add white quiet zone border required by ArUco detector
        bordered = cv2.copyMakeBorder(
            patch, 12, 12, 12, 12, cv2.BORDER_CONSTANT, value=255
        )
        return cv2.cvtColor(bordered, cv2.COLOR_GRAY2BGR)

    def _render_synthetic_frame(
        self, camera_x_mm: float, camera_y_mm: float, camera_z_mm: float
    ) -> np.ndarray:
        """
        Renders a top-down 640x480 BGR image of the course bed from the camera's
        current (camera_x_mm, camera_y_mm, camera_z_mm) viewpoint, including all 4
        corner ArUco calibration fiducials and all unpicked blocks.
        """
        w, h = self.config.frame_width, self.config.frame_height
        render_kin = self.mock_ground_truth_kinematics or self.kinematics
        # Matte dark gray course surface
        frame = np.full((h, w, 3), (38, 42, 46), dtype=np.uint8)

        # Draw subtle 20mm grid lines on course floor
        for gx in range(0, int(self.config.workspace_x_mm) + 1, 20):
            u, _ = render_kin.world_to_pixel(
                gx, camera_y_mm, camera_x_mm, camera_y_mm, camera_z_mm, self.config.z_scan_mm
            )
            if 0 <= int(u) < w:
                cv2.line(frame, (int(u), 0), (int(u), h), (48, 52, 58), 1)
        for gy in range(0, int(self.config.workspace_y_mm) + 1, 20):
            _, v = render_kin.world_to_pixel(
                camera_x_mm, gy, camera_x_mm, camera_y_mm, camera_z_mm, self.config.z_scan_mm
            )
            if 0 <= int(v) < h:
                cv2.line(frame, (0, int(v)), (w, int(v)), (48, 52, 58), 1)

        # 1. Draw the 4 corner ArUco calibration fiducials (15x15 mm + 3mm quiet border = 21x21 mm)
        half_plate_mm = self.config.fiducial_size_mm / 2.0 + 3.0
        for mid, (fx_mm, fy_mm) in self.config.corner_fiducials_by_id.items():
            patch = self._synthetic_markers.get(mid, self._synthetic_marker_img)
            ph, pw = patch.shape[:2]
            dst_quad = np.array(
                [
                    render_kin.world_to_pixel(
                        fx_mm - half_plate_mm, fy_mm + half_plate_mm,
                        camera_x_mm, camera_y_mm, camera_z_mm, self.config.z_scan_mm,
                    ),
                    render_kin.world_to_pixel(
                        fx_mm + half_plate_mm, fy_mm + half_plate_mm,
                        camera_x_mm, camera_y_mm, camera_z_mm, self.config.z_scan_mm,
                    ),
                    render_kin.world_to_pixel(
                        fx_mm + half_plate_mm, fy_mm - half_plate_mm,
                        camera_x_mm, camera_y_mm, camera_z_mm, self.config.z_scan_mm,
                    ),
                    render_kin.world_to_pixel(
                        fx_mm - half_plate_mm, fy_mm - half_plate_mm,
                        camera_x_mm, camera_y_mm, camera_z_mm, self.config.z_scan_mm,
                    ),
                ],
                dtype=np.float32,
            )
            min_x = float(np.min(dst_quad[:, 0]))
            max_x = float(np.max(dst_quad[:, 0]))
            min_y = float(np.min(dst_quad[:, 1]))
            max_y = float(np.max(dst_quad[:, 1]))
            if max_x < 0 or min_x >= w or max_y < 0 or min_y >= h:
                continue
            src_quad = np.array(
                [[0, 0], [pw, 0], [pw, ph], [0, ph]], dtype=np.float32
            )
            M = cv2.getPerspectiveTransform(src_quad, dst_quad)
            warped = cv2.warpPerspective(patch, M, (w, h), flags=cv2.INTER_LINEAR)
            mask_poly = np.int32(dst_quad)
            cv2.fillConvexPoly(frame, mask_poly, (0, 0, 0))
            mask = np.zeros((h, w), dtype=np.uint8)
            cv2.fillConvexPoly(mask, mask_poly, 255)
            frame[mask > 0] = warped[mask > 0]

        # 2. Draw scattered colored blocks in BGR matching our HSV ranges
        bgr_map: Dict[str, Tuple[int, int, int]] = {
            "red": (35, 35, 225),
            "green": (50, 205, 50),
            "blue": (230, 110, 25),
            "yellow": (20, 215, 235),
            "white": (245, 245, 245),
        }

        for blk in sorted(self.simulated_blocks, key=lambda b: b.stack_level):
            if blk.picked:
                continue
            blk_top_h = (
                self.config.block_top_height_mm_at(blk.x_mm, blk.y_mm)
                + float(blk.stack_level) * self.config.block_height_mm
            )
            height_ratio = render_kin._height_ratio(
                camera_z_mm, self.config.z_scan_mm, blk_top_h
            )
            px_per_mm = 1.0 / (render_kin.kx_mm_per_px * height_ratio)
            bu, bv = render_kin.world_to_pixel(
                blk.x_mm,
                blk.y_mm,
                camera_x_mm,
                camera_y_mm,
                camera_z_mm,
                self.config.z_scan_mm,
                target_height_above_surface_mm=blk_top_h,
            )
            side_px = blk.size_mm * px_per_mm
            if -side_px <= bu <= w + side_px and -side_px <= bv <= h + side_px:
                rect_angle = float(blk.angle_deg) + float(render_kin.cam_skew_deg)
                rect = ((float(bu), float(bv)), (float(side_px), float(side_px * 0.88)), rect_angle)
                box = np.int32(cv2.boxPoints(rect))
                color_bgr = bgr_map.get(blk.color, (200, 200, 200))
                cv2.fillPoly(frame, [box], color_bgr)
                cv2.polylines(frame, [box], True, (20, 20, 20), 2, cv2.LINE_AA)

        return frame
