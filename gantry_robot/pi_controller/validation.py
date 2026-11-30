"""
Automated Multi-Trial Validation, De-Sorting, Analytics & Course Mosaic Caching
for the HUE-DINI Gantry Robot.

Design Invariant:
  The runtime sorting state machine and OpenCV vision pipeline remain completely
  blind to ground-truth expectations (such as the aluminum cube always being red
  or expected cube counts/placements). All ground-truth assumptions and de-sort
  locations are evaluated strictly post-hoc inside ValidationAnalytics.
"""

from __future__ import annotations

import csv
from dataclasses import asdict, dataclass, field
from datetime import datetime
import io
import json
import logging
import math
from pathlib import Path
import random
import re
import shutil
import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .config import GantryConfig
from .kinematics import EyeInHandKinematics, WorldCatalogAndPlanner

logger = logging.getLogger("gantry.validation")

VALID_IMAGE_KINDS = (
    "before_raw",
    "before_annotated",
    "after_raw",
    "after_annotated",
)


def _safe_id(val: str) -> str:
    if not val or not re.fullmatch(r"[A-Za-z0-9_-]+", val):
        raise ValueError(f"Invalid identifier: {val!r}")
    return val


def _stats_summary(values: Sequence[float]) -> Dict[str, Optional[float]]:
    clean = [float(v) for v in values if v is not None and math.isfinite(float(v))]
    if not clean:
        return {
            "count": 0,
            "mean": None,
            "min": None,
            "max": None,
            "median": None,
            "std": None,
            "p95": None,
        }
    arr = np.array(clean, dtype=np.float64)
    return {
        "count": int(arr.size),
        "mean": round(float(np.mean(arr)), 3),
        "min": round(float(np.min(arr)), 3),
        "max": round(float(np.max(arr)), 3),
        "median": round(float(np.median(arr)), 3),
        "std": round(float(np.std(arr)), 3),
        "p95": round(float(np.percentile(arr, 95)), 3),
    }


@dataclass
class ValidationConfig:
    """Configuration for an automated multi-trial validation & de-sort suite."""

    num_trials: int = 5
    min_cube_spacing_mm: float = 44.0
    recalibrate_each_trial: bool = True
    random_rotations: bool = True
    rotation_max_deg: float = 85.0
    allow_aluminum_pedestal_scatter: bool = True
    attempt_recovery_sort: bool = True
    expected_counts_by_color: Dict[str, int] = field(
        default_factory=lambda: {"red": 4, "green": 3, "blue": 3}
    )
    expected_aluminum_count: int = 1
    expected_aluminum_color: str = "red"
    solenoid_cooldown_s: float = 0.5
    random_seed: Optional[int] = None

    @classmethod
    def from_dict(cls, data: Optional[Dict[str, Any]]) -> "ValidationConfig":
        raw = dict(data or {})
        num_trials = max(1, min(100, int(raw.get("num_trials", 5))))
        spacing = max(34.0, min(58.0, float(raw.get("min_cube_spacing_mm", 44.0))))
        rot_max = max(0.0, min(89.0, float(raw.get("rotation_max_deg", 85.0))))
        cooldown = max(0.0, min(5.0, float(raw.get("solenoid_cooldown_s", 0.5))))
        exp_colors = raw.get("expected_counts_by_color")
        if isinstance(exp_colors, dict) and exp_colors:
            counts = {str(k).lower(): max(0, int(v)) for k, v in exp_colors.items()}
        else:
            counts = {"red": 4, "green": 3, "blue": 3}
        seed_val = raw.get("random_seed")
        seed = int(seed_val) if seed_val not in (None, "", "null") else None
        return cls(
            num_trials=num_trials,
            min_cube_spacing_mm=round(spacing, 1),
            recalibrate_each_trial=bool(raw.get("recalibrate_each_trial", True)),
            random_rotations=bool(raw.get("random_rotations", True)),
            rotation_max_deg=round(rot_max, 1),
            allow_aluminum_pedestal_scatter=bool(raw.get("allow_aluminum_pedestal_scatter", True)),
            attempt_recovery_sort=bool(raw.get("attempt_recovery_sort", True)),
            expected_counts_by_color=counts,
            expected_aluminum_count=max(0, int(raw.get("expected_aluminum_count", 1))),
            expected_aluminum_color=str(raw.get("expected_aluminum_color", "red")).lower(),
            solenoid_cooldown_s=round(cooldown, 2),
            random_seed=seed,
        )

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


class CourseMosaicStitcher:
    """
    Lightweight streaming Voronoi orthomosaic stitcher for the 284.0 x 167.4 mm plate.
    Designed for Raspberry Pi Zero W (512 MB RAM): accumulates one tile at a time
    onto a fixed ~1.2 MB BGR buffer without retaining raw scan frames in memory.
    """

    def __init__(
        self,
        config: GantryConfig,
        kinematics: EyeInHandKinematics,
        px_per_mm: float = 3.0,
        projection_height_mm: Optional[float] = None,
    ):
        self.config = config
        self.kinematics = kinematics
        self.px_per_mm = float(px_per_mm)
        self.projection_height_mm = (
            float(config.block_height_mm)
            if projection_height_mm is None
            else float(projection_height_mm)
        )
        self.width = int(round(config.workspace_x_mm * self.px_per_mm))
        self.height = int(round(config.workspace_y_mm * self.px_per_mm))

        self._mosaic = np.full((self.height, self.width, 3), (24, 28, 34), dtype=np.uint8)
        self._best_d2 = np.full((self.height, self.width), np.inf, dtype=np.float32)

        xs = (np.arange(self.width, dtype=np.float32) + 0.5) / np.float32(self.px_per_mm)
        ys = np.float32(config.workspace_y_mm) - (
            (np.arange(self.height, dtype=np.float32) + 0.5) / np.float32(self.px_per_mm)
        )
        self._grid_x, self._grid_y = np.meshgrid(xs, ys)
        self.tile_count = 0

    def plate_to_canvas(self, plate_x_mm: float, plate_y_mm: float) -> Tuple[float, float]:
        return (
            float(plate_x_mm) * self.px_per_mm,
            (self.config.workspace_y_mm - float(plate_y_mm)) * self.px_per_mm,
        )

    def add_tile(
        self,
        frame: np.ndarray,
        motor_x_mm: float,
        motor_y_mm: float,
        motor_z_mm: float,
    ) -> None:
        if frame is None or frame.size == 0:
            return
        fh, fw = frame.shape[:2]
        src_u = [fw * 0.2, fw * 0.8, fw * 0.2]
        src_v = [fh * 0.2, fh * 0.2, fh * 0.8]
        src_pts = np.array(
            [[src_u[i], src_v[i]] for i in range(3)], dtype=np.float32
        )
        dst_list = []
        for u, v in zip(src_u, src_v):
            px, py = self.kinematics.pixel_to_world_mm(
                u,
                v,
                motor_x_mm,
                motor_y_mm,
                motor_z_mm,
                self.config.z_scan_mm,
                target_height_above_surface_mm=self.projection_height_mm,
            )
            dst_list.append(self.plate_to_canvas(px, py))
        dst_pts = np.array(dst_list, dtype=np.float32)

        mat = cv2.getAffineTransform(src_pts, dst_pts)
        warped = cv2.warpAffine(
            frame,
            mat,
            (self.width, self.height),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(0, 0, 0),
        )
        src_mask = np.zeros((fh, fw), dtype=np.uint8)
        inset = 4
        if fh > 2 * inset and fw > 2 * inset:
            src_mask[inset : fh - inset, inset : fw - inset] = 255
        else:
            src_mask[:, :] = 255
        warped_mask = cv2.warpAffine(
            src_mask,
            mat,
            (self.width, self.height),
            flags=cv2.INTER_NEAREST,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=0,
        )

        cam_px, cam_py = self.kinematics.pixel_to_world_mm(
            fw / 2.0,
            fh / 2.0,
            motor_x_mm,
            motor_y_mm,
            motor_z_mm,
            self.config.z_scan_mm,
            target_height_above_surface_mm=self.projection_height_mm,
        )
        d2 = (self._grid_x - np.float32(cam_px)) ** 2 + (
            self._grid_y - np.float32(cam_py)
        ) ** 2
        update = (warped_mask > 128) & (d2 < self._best_d2)
        self._mosaic[update] = warped[update]
        self._best_d2[update] = d2[update]
        self.tile_count += 1

    def finalize_raw(self) -> np.ndarray:
        return self._mosaic.copy()

    def _draw_rotated_cube(
        self,
        img: np.ndarray,
        x_mm: float,
        y_mm: float,
        angle_deg: float,
        size_mm: float,
        color_bgr: Tuple[int, int, int],
        thickness: int = 2,
        dashed: bool = False,
    ) -> None:
        half = size_mm / 2.0
        rad = math.radians(-angle_deg)
        c, s = math.cos(rad), math.sin(rad)
        corners_local = [(-half, -half), (half, -half), (half, half), (-half, half)]
        pts = []
        for lx, ly in corners_local:
            px = x_mm + lx * c - ly * s
            py = y_mm + lx * s + ly * c
            cu, cv = self.plate_to_canvas(px, py)
            pts.append((int(round(cu)), int(round(cv))))

        if not dashed:
            cv2.polylines(img, [np.array(pts, dtype=np.int32)], True, color_bgr, thickness, cv2.LINE_AA)
            return

        for idx in range(4):
            p1 = pts[idx]
            p2 = pts[(idx + 1) % 4]
            dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
            steps = max(2, int(dist / 6.0))
            for k in range(0, steps, 2):
                t0 = k / steps
                t1 = min(1.0, (k + 1) / steps)
                a = (int(p1[0] + (p2[0] - p1[0]) * t0), int(p1[1] + (p2[1] - p1[1]) * t0))
                b = (int(p1[0] + (p2[0] - p1[0]) * t1), int(p1[1] + (p2[1] - p1[1]) * t1))
                cv2.line(img, a, b, color_bgr, thickness, cv2.LINE_AA)

    def render_annotated(
        self,
        raw_mosaic: np.ndarray,
        blocks: Sequence[Dict[str, Any]],
        stack_zones_mm: Dict[str, Tuple[float, float, float]],
        aluminum_platform_size_mm: float,
        ground_truth_placements: Optional[Sequence[Dict[str, Any]]] = None,
        leftover_blocks: Optional[Sequence[Dict[str, Any]]] = None,
        stack_counts: Optional[Dict[str, int]] = None,
        title: str = "",
    ) -> np.ndarray:
        out = raw_mosaic.copy()
        cfg = self.config

        # 1. Playable course outline
        c0 = self.plate_to_canvas(cfg.course_origin_x_mm, cfg.course_origin_y_mm + cfg.course_width_y_mm)
        c1 = self.plate_to_canvas(cfg.course_origin_x_mm + cfg.course_length_x_mm, cfg.course_origin_y_mm)
        cv2.rectangle(
            out,
            (int(round(c0[0])), int(round(c0[1]))),
            (int(round(c1[0])), int(round(c1[1]))),
            (130, 145, 165),
            1,
            cv2.LINE_AA,
        )

        # 2. Corner ArUco fiducial footprints
        f_half = cfg.fiducial_size_mm / 2.0
        for mid, (fx, fy) in cfg.corner_fiducials_by_id.items():
            p0 = self.plate_to_canvas(fx - f_half, fy + f_half)
            p1 = self.plate_to_canvas(fx + f_half, fy - f_half)
            cv2.rectangle(
                out,
                (int(round(p0[0])), int(round(p0[1]))),
                (int(round(p1[0])), int(round(p1[1]))),
                (180, 180, 180),
                1,
            )
            cv2.putText(
                out,
                f"A{mid}",
                (int(round(p0[0])) + 2, int(round(p0[1])) + 12),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.35,
                (210, 210, 210),
                1,
                cv2.LINE_AA,
            )

        # 3. Aluminum pedestal outline & laydown zone boxes
        alum = stack_zones_mm.get("aluminum")
        if alum is not None and aluminum_platform_size_mm > 0:
            ah = aluminum_platform_size_mm / 2.0
            a0 = self.plate_to_canvas(alum[0] - ah, alum[1] + ah)
            a1 = self.plate_to_canvas(alum[0] + ah, alum[1] - ah)
            cv2.rectangle(
                out,
                (int(round(a0[0])), int(round(a0[1]))),
                (int(round(a1[0])), int(round(a1[1]))),
                (180, 195, 210),
                1,
                cv2.LINE_AA,
            )

        zone_bgr = {
            "red": (80, 80, 255),
            "green": (80, 230, 90),
            "blue": (255, 150, 60),
            "aluminum": (210, 215, 225),
        }
        for zk, (zx, zy, _zz) in stack_zones_mm.items():
            z0 = self.plate_to_canvas(zx - 11.0, zy + 11.0)
            z1 = self.plate_to_canvas(zx + 11.0, zy - 11.0)
            col = zone_bgr.get(zk, (200, 200, 200))
            cv2.rectangle(
                out,
                (int(round(z0[0])), int(round(z0[1]))),
                (int(round(z1[0])), int(round(z1[1]))),
                col,
                1,
                cv2.LINE_AA,
            )
            cnt = stack_counts.get(zk, 0) if stack_counts else None
            lbl = f"{zk.upper()[:4]}:{cnt}" if cnt is not None else zk.upper()[:4]
            cv2.putText(
                out,
                lbl,
                (int(round(z0[0])), max(14, int(round(z0[1])) - 4)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                col,
                1,
                cv2.LINE_AA,
            )

        # 4. Ground-truth de-sort placements (dashed cyan)
        if ground_truth_placements:
            for idx, gt in enumerate(ground_truth_placements, start=1):
                gx = float(gt["x_mm"])
                gy = float(gt["y_mm"])
                gang = float(gt.get("angle_deg", 0.0))
                self._draw_rotated_cube(
                    out, gx, gy, gang, cfg.block_size_mm + 2.0, (255, 230, 80), thickness=1, dashed=True
                )
                cu, cv = self.plate_to_canvas(gx, gy)
                cv2.putText(
                    out,
                    f"GT{idx}",
                    (int(round(cu)) - 14, int(round(cv)) + 16),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.34,
                    (255, 235, 110),
                    1,
                    cv2.LINE_AA,
                )

        # 5. Detected catalog blocks
        color_bgr_map = {
            "red": (60, 75, 255),
            "green": (70, 235, 95),
            "blue": (255, 145, 55),
            "yellow": (40, 225, 245),
        }
        for b in blocks:
            bx = float(b["x_mm"])
            by = float(b["y_mm"])
            bang = float(b.get("angle_deg", 0.0))
            bcol = str(b.get("color", "white")).lower()
            bgr = color_bgr_map.get(bcol, (230, 230, 230))
            self._draw_rotated_cube(out, bx, by, bang, cfg.block_size_mm, bgr, thickness=2, dashed=False)
            cu, cv = self.plate_to_canvas(bx, by)
            ci = (int(round(cu)), int(round(cv)))
            cv2.circle(out, ci, 3, (255, 255, 255), -1)
            bid = b.get("id", "?")
            txt = f"#{bid} {bcol[0].upper()} ({bx:.0f},{by:.0f})"
            cv2.putText(
                out,
                txt,
                (max(4, ci[0] - 28), max(34, ci[1] - 12)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.34,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

        # 6. Leftover blocks warning markers (After scan)
        if leftover_blocks:
            for lb in leftover_blocks:
                lx = float(lb["x_mm"])
                ly = float(lb["y_mm"])
                cu, cv = self.plate_to_canvas(lx, ly)
                ci = (int(round(cu)), int(round(cv)))
                cv2.circle(out, ci, 20, (50, 50, 255), 2, cv2.LINE_AA)
                cv2.putText(
                    out,
                    f"LEFTOVER {str(lb.get('color', '')).upper()}",
                    (max(4, ci[0] - 40), min(self.height - 6, ci[1] + 28)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.4,
                    (90, 90, 255),
                    1,
                    cv2.LINE_AA,
                )

        # 7. Top HUD banner
        cv2.rectangle(out, (0, 0), (self.width, 22), (14, 18, 24), -1)
        hud = f"{title} | {self.px_per_mm:.1f} px/mm | Tiles: {self.tile_count}"
        cv2.putText(
            out,
            hud,
            (8, 15),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.44,
            (230, 238, 248),
            1,
            cv2.LINE_AA,
        )
        return out

    @staticmethod
    def save_jpeg(img: np.ndarray, path: Path, quality: int = 82) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        if not ok:
            raise RuntimeError(f"Failed to encode JPEG for {path}")
        path.write_bytes(buf.tobytes())


class DeSortPlanner:
    """
    Plans collision-free de-sorting from sorted stacks back to randomized,
    well-spaced flat-floor course coordinates for subsequent validation trials.
    """

    @staticmethod
    def _is_visible_in_scan_grid(
        x_mm: float,
        y_mm: float,
        kinematics: EyeInHandKinematics,
        config: GantryConfig,
        margin_px: float = 64.0,
    ) -> bool:
        w, h = config.frame_width, config.frame_height
        z_scan = config.z_scan_mm
        top_h = config.block_top_height_mm_at(x_mm, y_mm)
        for gx, gy in config.scan_grid_points_mm:
            u, v = kinematics.world_to_pixel(
                x_mm,
                y_mm,
                gx,
                gy,
                z_scan,
                z_scan,
                target_height_above_surface_mm=top_h,
            )
            if margin_px <= u <= (w - margin_px) and margin_px <= v <= (h - margin_px):
                return True
        return False

    @classmethod
    def _has_solenoid_clearance(
        cls,
        x_mm: float,
        y_mm: float,
        angle_deg: float,
        grip_my_mm: float,
        other_cubes: Sequence[Tuple[float, float]],
        config: GantryConfig,
        plate_yaw_deg: float,
        min_clear_mm: float = 4.0,
    ) -> bool:
        # 1. Check drop orientation (cube orientation on floor, or 0 deg? During de-sort, drop is at target_angle_deg)
        eff_yaw = plate_yaw_deg if abs(plate_yaw_deg) >= 0.5 else 0.0
        drop_servo = round((angle_deg + eff_yaw) % 90.0, 1)
        if drop_servo >= 89.0:
            drop_servo = 0.0
        pick_candidates = WorldCatalogAndPlanner.valid_pick_servo_angles(
            drop_servo,
            grip_my_mm,
            config.servo_zero_offset_deg,
            config.servo_max_logical_deg,
        )

        # Square cubes are symmetric under +90 deg; require at least one valid servo angle to clear
        def _clears_all(ang: float) -> bool:
            for ox, oy in other_cubes:
                if abs(x_mm - ox) > 68.0 or abs(y_mm - oy) > 68.0:
                    continue
                clr = WorldCatalogAndPlanner.solenoid_box_clearance_mm(
                    x_mm,
                    y_mm,
                    ang,
                    ox - 10.0,
                    ox + 10.0,
                    oy - 10.0,
                    oy + 10.0,
                )
                if clr < min_clear_mm:
                    return False
            return True

        return any(_clears_all(pa) for pa in pick_candidates)

    @staticmethod
    def _is_pedestal_safe(
        x_mm: float,
        y_mm: float,
        config: GantryConfig,
        allow_pedestal: bool,
    ) -> bool:
        """
        Ensures a 20x20 mm cube (rotated up to 45 deg -> 14.14 mm half-diagonal) either clears
        the raised aluminum pedestal completely (>= 22.0 mm away) or sits cleanly inset inside it
        (>= 16.5 mm from all pedestal edges) so it never straddles or tips off the 12.95 mm step.
        """
        if config.distance_to_aluminum_platform(x_mm, y_mm) >= 22.0:
            return True
        if not allow_pedestal:
            return False
        alum = config.stack_zones_mm.get("aluminum")
        if alum is None or config.aluminum_platform_size_mm <= 0.0:
            return True
        ax, ay, _ = alum
        half = config.aluminum_platform_size_mm / 2.0
        inset = 16.5
        return (
            (ax - half + inset) <= x_mm <= (ax + half - inset)
            and (ay - half + inset) <= y_mm <= (ay + half - inset)
        )

    @classmethod
    def sample_random_targets(
        cls,
        count: int,
        kinematics: EyeInHandKinematics,
        config: GantryConfig,
        existing_obstacles: Sequence[Tuple[float, float]] = (),
        min_spacing_mm: float = 44.0,
        random_rotations: bool = True,
        rotation_max_deg: float = 85.0,
        allow_pedestal: bool = True,
        rng: Optional[random.Random] = None,
    ) -> List[Dict[str, float]]:
        if count <= 0:
            return []
        rand = rng or random.Random()
        obstacles = [(float(ox), float(oy)) for ox, oy in existing_obstacles]
        fiducials = list(config.corner_fiducials_by_id.values())
        plate_yaw = float(getattr(kinematics, "plate_yaw_deg", 0.0))
        min_grip_y = max(float(config.servo_safe_y_mm) + 4.0, 14.0)

        # Precompute reachable, FOV-visible, obstacle-clear (x, y) cells on 6 mm lattice
        base_pool: List[Tuple[float, float, float]] = []
        for gx_i in range(35, 251, 6):
            for gy_i in range(20, 127, 6):
                x = float(gx_i)
                y = float(gy_i)
                grip_mx, grip_my = kinematics.plate_to_gripper_motor(x, y)
                if not (6.0 <= grip_mx <= config.travel_x_mm - 6.0):
                    continue
                if not (min_grip_y <= grip_my <= config.travel_y_mm - 6.0):
                    continue
                if not cls._is_pedestal_safe(x, y, config, allow_pedestal):
                    continue
                if any(math.hypot(x - fx, y - fy) < 36.0 for fx, fy in fiducials):
                    continue
                if not cls._is_visible_in_scan_grid(x, y, kinematics, config, margin_px=64.0):
                    continue
                cam_mx, cam_my = kinematics.plate_to_camera_motor(x, y)
                cm_x = max(0.0, min(config.travel_x_mm, cam_mx))
                cm_y = max(0.0, min(config.travel_y_mm, cam_my))
                u_fa, v_fa = kinematics.world_to_pixel(
                    x,
                    y,
                    cm_x,
                    cm_y,
                    config.z_scan_mm,
                    config.z_scan_mm,
                    target_height_above_surface_mm=config.block_top_height_mm_at(x, y),
                )
                if not (
                    64.0 <= u_fa <= config.frame_width - 64.0
                    and 64.0 <= v_fa <= config.frame_height - 64.0
                ):
                    continue
                base_pool.append((x, y, grip_my))

        spacing_levels: List[float] = []
        sp = float(min_spacing_mm)
        while sp >= 36.0:
            spacing_levels.append(round(sp, 1))
            sp -= 2.0
        if 36.0 not in spacing_levels:
            spacing_levels.append(36.0)

        for req_spacing in spacing_levels:
            level_pool = [
                pt
                for pt in base_pool
                if all(math.hypot(pt[0] - ox, pt[1] - oy) >= req_spacing for ox, oy in obstacles)
            ]
            for _restart in range(30):
                rem = list(level_pool)
                rand.shuffle(rem)
                chosen: List[Dict[str, float]] = []
                while len(chosen) < count and rem:
                    picked = False
                    for _try in range(min(len(rem), 24)):
                        idx = rand.randrange(len(rem))
                        px, py, _ = rem[idx]
                        x = round(px + rand.uniform(-2.0, 2.0), 1)
                        y = round(py + rand.uniform(-2.0, 2.0), 1)
                        grip_mx, grip_my = kinematics.plate_to_gripper_motor(x, y)
                        if not (6.0 <= grip_mx <= config.travel_x_mm - 6.0):
                            rem.pop(idx)
                            continue
                        if not (min_grip_y <= grip_my <= config.travel_y_mm - 6.0):
                            rem.pop(idx)
                            continue
                        if not cls._is_pedestal_safe(x, y, config, allow_pedestal):
                            rem.pop(idx)
                            continue
                        if any(math.hypot(x - ox, y - oy) < req_spacing for ox, oy in obstacles):
                            rem.pop(idx)
                            continue
                        if any(math.hypot(x - c["x_mm"], y - c["y_mm"]) < req_spacing for c in chosen):
                            rem.pop(idx)
                            continue

                        other_pts = obstacles + [(c["x_mm"], c["y_mm"]) for c in chosen]
                        req_clear = 4.0 if req_spacing > 38.0 else 2.5
                        ang_candidates = (
                            [round(rand.uniform(0.0, float(rotation_max_deg)), 1) for _ in range(6)]
                            if random_rotations
                            else [0.0]
                        )
                        for ang in ang_candidates:
                            if not cls._has_solenoid_clearance(
                                x, y, ang, grip_my, other_pts, config, plate_yaw, min_clear_mm=req_clear
                            ):
                                continue
                            prev_ok = True
                            for c in chosen:
                                _, c_my = kinematics.plate_to_gripper_motor(c["x_mm"], c["y_mm"])
                                if not cls._has_solenoid_clearance(
                                    c["x_mm"],
                                    c["y_mm"],
                                    c["angle_deg"],
                                    c_my,
                                    [(x, y)],
                                    config,
                                    plate_yaw,
                                    min_clear_mm=req_clear,
                                ):
                                    prev_ok = False
                                    break
                            if prev_ok:
                                chosen.append({"x_mm": x, "y_mm": y, "angle_deg": ang})
                                rem.pop(idx)
                                rem = [
                                    p
                                    for p in rem
                                    if math.hypot(p[0] - x, p[1] - y) >= req_spacing - 2.5
                                ]
                                picked = True
                                break
                        if picked:
                            break
                        rem.pop(idx)
                    if not picked:
                        break

                if len(chosen) == count:
                    if req_spacing < min_spacing_mm:
                        logger.info(
                            "DeSortPlanner relaxed spacing from %.1f mm to %.1f mm to fit %d cubes.",
                            min_spacing_mm,
                            req_spacing,
                            count,
                        )
                    return chosen

        raise RuntimeError(
            f"Could not sample {count} collision-free de-sort positions on the course."
        )

    @classmethod
    def plan_desort_steps(
        cls,
        stack_layers: Dict[str, List[Dict[str, Any]]],
        targets: Sequence[Dict[str, float]],
        config: GantryConfig,
        existing_obstacles: Sequence[Tuple[float, float]] = (),
        plate_yaw_deg: float = 0.0,
        rng: Optional[random.Random] = None,
    ) -> List[Dict[str, Any]]:
        """
        Interleaves unstacking round-robin across stacks (red -> green -> blue -> aluminum)
        while preserving CAD Y-boom safety and assigning randomized course targets so
        colors distribute uniformly without spatial tranching.
        """
        stacks = {zk: list(layers) for zk, layers in stack_layers.items() if layers}
        total_cubes = sum(len(v) for v in stacks.values())
        if total_cubes == 0 or not targets:
            return []

        rand = rng or random.Random()
        remaining_targets: List[Tuple[float, Dict[str, float]]] = [
            (rand.random(), dict(t)) for t in targets[:total_cubes]
        ]
        placed_pts: List[Tuple[float, float]] = [(float(ox), float(oy)) for ox, oy in existing_obstacles]
        planner = WorldCatalogAndPlanner(
            dedup_radius_mm=config.deduplication_radius_mm,
            block_height_mm=config.block_height_mm,
        )
        eff_yaw = plate_yaw_deg if abs(plate_yaw_deg) >= 0.5 else 0.0

        zone_cycle = [zk for zk in ("red", "green", "blue", "aluminum") if zk in stacks]
        for zk in sorted(stacks.keys()):
            if zk not in zone_cycle:
                zone_cycle.append(zk)
        cycle_cursor = 0

        steps: List[Dict[str, Any]] = []
        step_idx = 0

        while any(stacks.values()) and remaining_targets:
            rem_counts = {zk: len(layers) for zk, layers in stacks.items() if layers}
            ordered_cycle = [
                zone_cycle[(cycle_cursor + offset) % len(zone_cycle)]
                for offset in range(len(zone_cycle))
                if zone_cycle[(cycle_cursor + offset) % len(zone_cycle)] in rem_counts
            ]

            # Pick top layer of the next CAD-boom-safe stack in round-robin color rotation
            chosen_zone = None
            for zk in ordered_cycle:
                zx, zy, zz = config.stack_zones_mm[zk]
                cnt = rem_counts[zk]
                pick_z_down = max(
                    0.0, (config.base_plate_z_down_mm - zz) - (cnt - 1) * config.block_height_mm
                )
                if planner.is_pose_boom_safe(
                    zx,
                    zy,
                    pick_z_down,
                    config.stack_zones_mm,
                    stack_counts=rem_counts,
                    ignore_zone=zk,
                    ee_angle_deg=0.0,
                ):
                    chosen_zone = zk
                    break
            if chosen_zone is None:
                chosen_zone = max(ordered_cycle, key=lambda zk: rem_counts[zk])
            cycle_cursor = (zone_cycle.index(chosen_zone) + 1) % len(zone_cycle)

            layer_info = stacks[chosen_zone].pop()
            rem_counts[chosen_zone] = len(stacks[chosen_zone])
            if not stacks[chosen_zone]:
                del stacks[chosen_zone]

            zx, zy, zz = config.stack_zones_mm[chosen_zone]
            layer_idx = int(layer_info.get("layer_index", rem_counts.get(chosen_zone, 0)))
            pick_z_down = round(
                max(0.0, (config.base_plate_z_down_mm - zz) - layer_idx * config.block_height_mm),
                2,
            )

            # Score targets randomly among those clear of remaining stacks, CAD boom, and solenoid footprint
            def _target_score(item: Tuple[float, Dict[str, float]]) -> Tuple[int, int, int, float]:
                rand_rank, t = item
                tx, ty, tang = float(t["x_mm"]), float(t["y_mm"]), float(t["angle_deg"])
                floor_z = config.surface_pick_z_down_mm(tx, ty)
                drop_ang = round((tang + eff_yaw) % 90.0, 1)
                if drop_ang >= 89.0:
                    drop_ang = 0.0
                est_grip_my = max(0.0, ty - 8.8)
                ang_candidates = WorldCatalogAndPlanner.valid_pick_servo_angles(
                    drop_ang,
                    est_grip_my,
                    config.servo_zero_offset_deg,
                    config.servo_max_logical_deg,
                )
                clear_of_rem_stacks = all(
                    math.hypot(tx - config.stack_zones_mm[zk][0], ty - config.stack_zones_mm[zk][1]) >= 34.0
                    for zk, c in rem_counts.items()
                    if c > 0 and zk in config.stack_zones_mm
                )
                boom_ok = any(
                    planner.is_pose_boom_safe(
                        tx,
                        ty,
                        floor_z,
                        config.stack_zones_mm,
                        stack_counts=rem_counts,
                        ee_angle_deg=cand_ang,
                    )
                    for cand_ang in ang_candidates
                )
                sol_ok = False
                for cand_ang in ang_candidates:
                    sol_clear_placed = min(
                        (
                            WorldCatalogAndPlanner.solenoid_box_clearance_mm(
                                tx, ty, cand_ang, px - 10.0, px + 10.0, py - 10.0, py + 10.0
                            )
                            for px, py in placed_pts
                        ),
                        default=99.0,
                    )
                    sol_clear_stacks = min(
                        (
                            WorldCatalogAndPlanner.solenoid_box_clearance_mm(
                                tx,
                                ty,
                                cand_ang,
                                config.stack_zones_mm[zk][0] - 10.0,
                                config.stack_zones_mm[zk][0] + 10.0,
                                config.stack_zones_mm[zk][1] - 10.0,
                                config.stack_zones_mm[zk][1] + 10.0,
                            )
                            for zk, c in rem_counts.items()
                            if c > 0 and zk in config.stack_zones_mm
                        ),
                        default=99.0,
                    )
                    if min(sol_clear_placed, sol_clear_stacks) >= 2.5:
                        sol_ok = True
                        break
                return (
                    0 if clear_of_rem_stacks else 1,
                    0 if boom_ok else 1,
                    0 if sol_ok else 1,
                    rand_rank,
                )

            best_item = min(remaining_targets, key=_target_score)
            remaining_targets.remove(best_item)
            _, best_target = best_item
            placed_pts.append((float(best_target["x_mm"]), float(best_target["y_mm"])))

            step_idx += 1
            steps.append(
                {
                    "step_index": step_idx,
                    "source_zone": chosen_zone,
                    "source_layer": layer_idx,
                    "source_x_mm": round(zx, 2),
                    "source_y_mm": round(zy, 2),
                    "source_z_up_mm": round(zz + layer_idx * config.block_height_mm, 2),
                    "source_z_down_mm": pick_z_down,
                    "source_block_id": layer_info.get("block_id"),
                    "source_color": layer_info.get("color"),
                    "source_mass_g": layer_info.get("mass_g"),
                    "source_mass_class": layer_info.get("mass_class"),
                    "target_x_mm": round(float(best_target["x_mm"]), 2),
                    "target_y_mm": round(float(best_target["y_mm"]), 2),
                    "target_angle_deg": round(float(best_target["angle_deg"]), 1),
                }
            )

        return steps


class ValidationAnalytics:
    """Post-hoc accuracy, timing, confusion-matrix, and spatial-heatmap analyzer."""

    GRID_COLS = 14
    GRID_ROWS = 9

    @staticmethod
    def _angle_diff_90(a: float, b: float) -> float:
        d = abs((float(a) - float(b)) % 90.0)
        return min(d, 90.0 - d)

    @classmethod
    def _match_ground_truth(
        cls,
        ground_truth: Sequence[Dict[str, Any]],
        detected: Sequence[Dict[str, Any]],
    ) -> Dict[str, Any]:
        """Greedy minimum-distance matching between de-sorted GT placements and CV detections."""
        gt_list = list(ground_truth)
        det_list = list(detected)
        used_gt = set()
        used_det = set()
        matches: List[Dict[str, Any]] = []

        # Pass 1: same-color matches within 24 mm; Pass 2: any-color within 20 mm
        for pass_idx, max_dist in ((1, 24.0), (2, 20.0)):
            pairs: List[Tuple[float, int, int]] = []
            for gi, gt in enumerate(gt_list):
                if gi in used_gt:
                    continue
                for di, det in enumerate(det_list):
                    if di in used_det:
                        continue
                    if pass_idx == 1 and gt.get("color") and str(gt.get("color")).lower() != str(det.get("color", "")).lower():
                        continue
                    dist = math.hypot(float(gt["x_mm"]) - float(det["x_mm"]), float(gt["y_mm"]) - float(det["y_mm"]))
                    if dist <= max_dist:
                        pairs.append((dist, gi, di))
            pairs.sort(key=lambda t: t[0])
            for dist, gi, di in pairs:
                if gi in used_gt or di in used_det:
                    continue
                used_gt.add(gi)
                used_det.add(di)
                gt = gt_list[gi]
                det = det_list[di]
                ang_err = cls._angle_diff_90(gt.get("angle_deg", 0.0), det.get("angle_deg", 0.0))
                gt_col = str(gt.get("color", "")).lower() if gt.get("color") else None
                det_col = str(det.get("color", "")).lower()
                matches.append(
                    {
                        "gt_x_mm": round(float(gt["x_mm"]), 2),
                        "gt_y_mm": round(float(gt["y_mm"]), 2),
                        "gt_angle_deg": round(float(gt.get("angle_deg", 0.0)), 1),
                        "gt_color": gt_col,
                        "det_id": det.get("id"),
                        "det_x_mm": round(float(det["x_mm"]), 2),
                        "det_y_mm": round(float(det["y_mm"]), 2),
                        "det_angle_deg": round(float(det.get("angle_deg", 0.0)), 1),
                        "det_color": det_col,
                        "pos_err_mm": round(dist, 2),
                        "angle_err_deg": round(ang_err, 1),
                        "color_match": True if gt_col is None else (gt_col == det_col),
                    }
                )

        missed_gt = [gt_list[i] for i in range(len(gt_list)) if i not in used_gt]
        false_pos = [det_list[i] for i in range(len(det_list)) if i not in used_det]
        return {
            "matches": matches,
            "missed_gt": missed_gt,
            "false_positives": false_pos,
        }

    @classmethod
    def evaluate_trial(cls, trial: Dict[str, Any], cfg: ValidationConfig) -> Dict[str, Any]:
        trial_num = int(trial.get("trial_num", 1))
        cataloged = list(trial.get("cataloged_blocks") or [])
        pick_actions = list(trial.get("pick_actions") or [])
        recovery_actions = list(trial.get("recovery_actions") or [])
        final_scan = dict(trial.get("final_scan") or {})
        leftovers = list(final_scan.get("leftover_blocks") or [])
        gt_placements = trial.get("ground_truth_placements")
        phases = dict(trial.get("phase_durations_s") or {})
        desort_info = dict(trial.get("desort") or {})

        expected_total = sum(cfg.expected_counts_by_color.values())

        # --- 1. Timing stats ---
        # Action times (each pick attempt) & per-cube total placement time (merging STAGED + SUCCESS)
        action_durations: List[float] = []
        fine_align_times: List[float] = []
        pick_tare_times: List[float] = []
        weigh_times: List[float] = []
        stack_times: List[float] = []
        per_block_place_time: Dict[int, float] = {}

        for pa in pick_actions:
            dur = pa.get("duration_s")
            if dur is not None and math.isfinite(float(dur)):
                action_durations.append(float(dur))
                bid = pa.get("block_id")
                if bid is not None:
                    per_block_place_time[int(bid)] = per_block_place_time.get(int(bid), 0.0) + float(dur)
            for src_key, dst_list in (
                ("fine_align_s", fine_align_times),
                ("pick_tare_s", pick_tare_times),
                ("weigh_s", weigh_times),
                ("stack_s", stack_times),
            ):
                val = pa.get(src_key)
                if val is not None and math.isfinite(float(val)):
                    dst_list.append(float(val))

        successful_block_ids = {
            int(pa["block_id"])
            for pa in pick_actions
            if pa.get("status") == "SUCCESS" and pa.get("block_id") is not None
        }
        placement_durations = [
            per_block_place_time[bid]
            for bid in sorted(successful_block_ids)
            if bid in per_block_place_time
        ]

        # --- 2. Detection accuracy & GT comparison ---
        gt_match_info = None
        if gt_placements:
            gt_match_info = cls._match_ground_truth(gt_placements, cataloged)
            matched = gt_match_info["matches"]
            missed_gt = gt_match_info["missed_gt"]
            false_pos = gt_match_info["false_positives"]
            detected_true = len(matched)
            missed_count = max(len(missed_gt), len(leftovers))
            fp_count = len(false_pos)
            color_mismatches = [m for m in matched if not m["color_match"]]
        else:
            matched = []
            missed_gt = []
            false_pos = []
            color_mismatches = []
            # Trial 1: evaluate against expected counts & final-scan leftovers
            extra_blocks = max(0, len(cataloged) - expected_total)
            shortfall = max(0, expected_total - len(cataloged))
            missed_count = max(shortfall, len(leftovers))
            # Check picks that saw neither fine-align block nor press contact force
            ghost_picks = [
                pa
                for pa in pick_actions
                if pa.get("status") != "STAGED"
                and not pa.get("fine_align_found", True)
                and not pa.get("press_force_hit", True)
            ]
            fp_count = max(extra_blocks, len(ghost_picks))
            detected_true = max(0, min(expected_total, len(cataloged) - extra_blocks))

        counts_by_color: Dict[str, int] = {}
        for b in cataloged:
            c = str(b.get("color", "unknown")).lower()
            counts_by_color[c] = counts_by_color.get(c, 0) + 1

        # --- 3. Load-cell & Aluminum vs Plastic confusion matrix (post-hoc only!) ---
        all_actions = pick_actions + recovery_actions
        final_weighed_by_block: Dict[Tuple[str, int], Dict[str, Any]] = {}
        weigh_history_by_block: Dict[Tuple[str, int], List[float]] = {}
        tare_attempts = 0
        tare_successes = 0
        weigh_errors = 0

        for src_tag, act_list in (("primary", pick_actions), ("recovery", recovery_actions)):
            for pa in act_list:
                if pa.get("tare_success") is not None:
                    tare_attempts += 1
                    if pa.get("tare_success"):
                        tare_successes += 1
                if pa.get("error") and "weigh" in str(pa.get("error")).lower():
                    weigh_errors += 1
                mass_g = pa.get("measured_mass_g")
                mass_cls = pa.get("mass_class")
                bid = pa.get("block_id")
                if mass_g is not None and mass_cls and bid is not None:
                    key = (src_tag, int(bid))
                    final_weighed_by_block[key] = {
                        "block_id": int(bid),
                        "source": src_tag,
                        "color": str(pa.get("color", "")).lower(),
                        "mass_g": float(mass_g),
                        "mass_class": str(mass_cls).lower(),
                        "x_mm": float(pa.get("refined_plate_x") or pa.get("target_plate_x") or 0.0),
                        "y_mm": float(pa.get("refined_plate_y") or pa.get("target_plate_y") or 0.0),
                    }
                    weigh_history_by_block.setdefault(key, []).append(float(mass_g))

        weighed_items = list(final_weighed_by_block.values())
        al_color = cfg.expected_aluminum_color.lower()
        exp_al = cfg.expected_aluminum_count

        al_color_items = [w for w in weighed_items if w["color"] == al_color]
        non_al_color_items = [w for w in weighed_items if w["color"] != al_color]

        fp_non_al = [w for w in non_al_color_items if w["mass_class"] == "aluminum"]
        tn_non_al_count = len(non_al_color_items) - len(fp_non_al)

        k_al_in_red = [w for w in al_color_items if w["mass_class"] == "aluminum"]
        tp = min(exp_al, len(k_al_in_red))
        fp_al_red = max(0, len(k_al_in_red) - exp_al)
        fn = max(0, exp_al - len(k_al_in_red))
        tn_al_red_count = max(0, len(al_color_items) - tp - fp_al_red - fn)

        fp = len(fp_non_al) + fp_al_red
        tn = tn_non_al_count + tn_al_red_count

        # Repeat-weigh consistency for blocks staged and re-weighed
        repeat_weigh_deltas: List[float] = []
        for masses in weigh_history_by_block.values():
            if len(masses) >= 2:
                repeat_weigh_deltas.append(round(max(masses) - min(masses), 3))

        # --- 4. Mechanical & spatial error events ---
        error_events: List[Dict[str, Any]] = []

        for b in cataloged:
            error_events.append(
                {
                    "trial_num": trial_num,
                    "category": "coverage",
                    "subcategory": "cataloged_block",
                    "x_mm": round(float(b["x_mm"]), 2),
                    "y_mm": round(float(b["y_mm"]), 2),
                    "value": 1.0,
                    "color": str(b.get("color", "")).lower(),
                    "label": f"T{trial_num} #{b.get('id')} {str(b.get('color', '')).upper()}",
                }
            )

        for gt in missed_gt:
            error_events.append(
                {
                    "trial_num": trial_num,
                    "category": "detection",
                    "subcategory": "missed_gt",
                    "x_mm": round(float(gt["x_mm"]), 2),
                    "y_mm": round(float(gt["y_mm"]), 2),
                    "value": 1.0,
                    "color": str(gt.get("color", "")).lower(),
                    "label": f"T{trial_num} Missed GT cube at ({gt['x_mm']:.1f}, {gt['y_mm']:.1f})",
                }
            )

        for lb in leftovers:
            error_events.append(
                {
                    "trial_num": trial_num,
                    "category": "detection",
                    "subcategory": "final_scan_leftover",
                    "x_mm": round(float(lb["x_mm"]), 2),
                    "y_mm": round(float(lb["y_mm"]), 2),
                    "value": 1.0,
                    "color": str(lb.get("color", "")).lower(),
                    "label": f"T{trial_num} Final-scan leftover ({str(lb.get('color', '')).upper()})",
                }
            )

        for fp_det in false_pos:
            error_events.append(
                {
                    "trial_num": trial_num,
                    "category": "detection",
                    "subcategory": "false_positive",
                    "x_mm": round(float(fp_det["x_mm"]), 2),
                    "y_mm": round(float(fp_det["y_mm"]), 2),
                    "value": 1.0,
                    "color": str(fp_det.get("color", "")).lower(),
                    "label": f"T{trial_num} False-positive detection #{fp_det.get('id')}",
                }
            )

        for cm in color_mismatches:
            error_events.append(
                {
                    "trial_num": trial_num,
                    "category": "detection",
                    "subcategory": "color_mismatch",
                    "x_mm": cm["det_x_mm"],
                    "y_mm": cm["det_y_mm"],
                    "value": 1.0,
                    "color": cm["det_color"],
                    "label": f"T{trial_num} Color mismatch: GT {cm['gt_color']} vs CV {cm['det_color']}",
                }
            )

        pick_retries_total = 0
        drop_retries_total = 0
        pick_failures = 0
        fine_hits = 0
        fine_misses = 0
        fine_errs: List[float] = []
        staging_count = 0

        for pa in all_actions:
            px = float(pa.get("refined_plate_x") or pa.get("target_plate_x") or 0.0)
            py = float(pa.get("refined_plate_y") or pa.get("target_plate_y") or 0.0)
            dx = float(pa.get("drop_plate_x") or px)
            dy = float(pa.get("drop_plate_y") or py)
            col = str(pa.get("color", "")).lower()

            if pa.get("status") == "STAGED":
                staging_count += 1
            if pa.get("status") == "FAILED":
                pick_failures += 1
                error_events.append(
                    {
                        "trial_num": trial_num,
                        "category": "pick",
                        "subcategory": "pick_failed",
                        "x_mm": round(px, 2),
                        "y_mm": round(py, 2),
                        "value": 1.0,
                        "color": col,
                        "label": f"T{trial_num} Pick failed #{pa.get('block_id')} ({pa.get('error', '')})",
                    }
                )

            pr = int(pa.get("pick_retries", 0) or 0)
            dr = int(pa.get("drop_retries", 0) or 0)
            pick_retries_total += pr
            drop_retries_total += dr
            if pr > 0:
                error_events.append(
                    {
                        "trial_num": trial_num,
                        "category": "pick",
                        "subcategory": "pick_retry",
                        "x_mm": round(px, 2),
                        "y_mm": round(py, 2),
                        "value": float(pr),
                        "color": col,
                        "label": f"T{trial_num} Pick retries={pr} on #{pa.get('block_id')}",
                    }
                )
            if dr > 0:
                error_events.append(
                    {
                        "trial_num": trial_num,
                        "category": "pick",
                        "subcategory": "drop_retry",
                        "x_mm": round(dx, 2),
                        "y_mm": round(dy, 2),
                        "value": float(dr),
                        "color": col,
                        "label": f"T{trial_num} Drop retries={dr} on #{pa.get('block_id')}",
                    }
                )

            if pa.get("fine_align_checked"):
                if pa.get("fine_align_found"):
                    fine_hits += 1
                    ferr = pa.get("fine_residual_err_mm")
                    if ferr is not None:
                        fine_errs.append(float(ferr))
                        error_events.append(
                            {
                                "trial_num": trial_num,
                                "category": "fine_align",
                                "subcategory": "residual_mm",
                                "x_mm": round(px, 2),
                                "y_mm": round(py, 2),
                                "value": round(float(ferr), 2),
                                "color": col,
                                "label": f"T{trial_num} Fine-align residual {float(ferr):.2f} mm (#{pa.get('block_id')})",
                            }
                        )
                else:
                    fine_misses += 1
                    error_events.append(
                        {
                            "trial_num": trial_num,
                            "category": "pick",
                            "subcategory": "fine_align_miss",
                            "x_mm": round(px, 2),
                            "y_mm": round(py, 2),
                            "value": 1.0,
                            "color": col,
                            "label": f"T{trial_num} Fine-align miss #{pa.get('block_id')}",
                        }
                    )

            if pa.get("tare_success") is False:
                error_events.append(
                    {
                        "trial_num": trial_num,
                        "category": "load_cell",
                        "subcategory": "tare_fail",
                        "x_mm": round(px, 2),
                        "y_mm": round(py, 2),
                        "value": 1.0,
                        "color": col,
                        "label": f"T{trial_num} Auto-tare failed before #{pa.get('block_id')}",
                    }
                )

        # Load-cell classification anomalies spatially placed at pick position
        for w in fp_non_al:
            error_events.append(
                {
                    "trial_num": trial_num,
                    "category": "load_cell",
                    "subcategory": "al_false_positive",
                    "x_mm": round(w["x_mm"], 2),
                    "y_mm": round(w["y_mm"], 2),
                    "value": 1.0,
                    "color": w["color"],
                    "label": f"T{trial_num} False-Alum on {w['color'].upper()} ({w['mass_g']:.2f} g)",
                }
            )
        if fp_al_red > 0:
            for w in k_al_in_red[exp_al:]:
                error_events.append(
                    {
                        "trial_num": trial_num,
                        "category": "load_cell",
                        "subcategory": "al_false_positive",
                        "x_mm": round(w["x_mm"], 2),
                        "y_mm": round(w["y_mm"], 2),
                        "value": 1.0,
                        "color": w["color"],
                        "label": f"T{trial_num} Extra Al on RED ({w['mass_g']:.2f} g)",
                    }
                )
        if fn > 0:
            for w in al_color_items:
                if w["mass_class"] != "aluminum":
                    error_events.append(
                        {
                            "trial_num": trial_num,
                            "category": "load_cell",
                            "subcategory": "al_false_negative",
                            "x_mm": round(w["x_mm"], 2),
                            "y_mm": round(w["y_mm"], 2),
                            "value": 1.0,
                            "color": w["color"],
                            "label": f"T{trial_num} Missed Al candidate RED ({w['mass_g']:.2f} g)",
                        }
                    )

        clean_final_scan = len(leftovers) == 0
        al_correct = tp == exp_al and fp == 0 and fn == 0
        perfect_trial = (
            len(cataloged) == expected_total
            and missed_count == 0
            and fp_count == 0
            and clean_final_scan
            and pick_failures == 0
            and al_correct
        )

        return {
            "trial_num": trial_num,
            "expected_total": expected_total,
            "cataloged_count": len(cataloged),
            "counts_by_color": counts_by_color,
            "detected_true_count": detected_true,
            "missed_count": missed_count,
            "false_positive_count": fp_count,
            "color_mismatch_count": len(color_mismatches),
            "clean_final_scan": clean_final_scan,
            "leftover_count": len(leftovers),
            "recovery_attempted": len(recovery_actions) > 0,
            "recovery_succeeded": sum(1 for r in recovery_actions if r.get("status") == "SUCCESS"),
            "recovery_failed": sum(1 for r in recovery_actions if r.get("status") == "FAILED"),
            "gt_matching": gt_match_info,
            "gt_pos_err_mm": _stats_summary([m["pos_err_mm"] for m in matched]),
            "gt_angle_err_deg": _stats_summary([m["angle_err_deg"] for m in matched]),
            "timing": {
                "placement_s": _stats_summary(placement_durations),
                "action_s": _stats_summary(action_durations),
                "fine_align_s": _stats_summary(fine_align_times),
                "pick_tare_s": _stats_summary(pick_tare_times),
                "weigh_s": _stats_summary(weigh_times),
                "stack_s": _stats_summary(stack_times),
                "phases_s": phases,
                "desort_duration_s": desort_info.get("duration_s"),
            },
            "load_cell": {
                "tp": tp,
                "tn": tn,
                "fp": fp,
                "fn": fn,
                "al_correct": al_correct,
                "tare_attempts": tare_attempts,
                "tare_successes": tare_successes,
                "weigh_errors": weigh_errors,
                "repeat_weigh_deltas_g": repeat_weigh_deltas,
                "weighed_blocks": weighed_items,
            },
            "mechanical": {
                "fine_align_hits": fine_hits,
                "fine_align_misses": fine_misses,
                "fine_residual_err_mm": _stats_summary(fine_errs),
                "pick_retries": pick_retries_total,
                "drop_retries": drop_retries_total,
                "pick_failures": pick_failures,
                "staging_events": staging_count,
                "desort_failed_steps": len(desort_info.get("failed_steps") or []),
            },
            "perfect_trial": perfect_trial,
            "error_events": error_events,
        }

    @classmethod
    def _build_heatmap_grid(
        cls,
        events: Sequence[Dict[str, Any]],
        config: GantryConfig,
        mode: str = "count",
    ) -> Dict[str, Any]:
        cols, rows = cls.GRID_COLS, cls.GRID_ROWS
        w_mm = config.workspace_x_mm
        h_mm = config.workspace_y_mm
        cell_w = w_mm / cols
        cell_h = h_mm / rows
        sum_grid = [[0.0 for _ in range(cols)] for _ in range(rows)]
        cnt_grid = [[0 for _ in range(cols)] for _ in range(rows)]
        for ev in events:
            x = float(ev.get("x_mm", 0.0))
            y = float(ev.get("y_mm", 0.0))
            c = max(0, min(cols - 1, int(x / cell_w)))
            r = max(0, min(rows - 1, int(y / cell_h)))
            sum_grid[r][c] += float(ev.get("value", 1.0))
            cnt_grid[r][c] += 1
        if mode == "mean":
            val_grid = [
                [round(sum_grid[r][c] / cnt_grid[r][c], 3) if cnt_grid[r][c] > 0 else 0.0 for c in range(cols)]
                for r in range(rows)
            ]
        else:
            val_grid = [[round(sum_grid[r][c], 3) for c in range(cols)] for r in range(rows)]
        return {
            "cols": cols,
            "rows": rows,
            "cell_w_mm": round(cell_w, 2),
            "cell_h_mm": round(cell_h, 2),
            "values": val_grid,
            "counts": cnt_grid,
        }

    @classmethod
    def aggregate_suite(
        cls,
        trials: Sequence[Dict[str, Any]],
        cfg: ValidationConfig,
        gantry_cfg: Optional[GantryConfig] = None,
    ) -> Dict[str, Any]:
        g_cfg = gantry_cfg or GantryConfig()

        all_place_s: List[float] = []
        all_action_s: List[float] = []
        all_fine_s: List[float] = []
        all_pick_tare_s: List[float] = []
        all_weigh_s: List[float] = []
        all_stack_s: List[float] = []
        all_sort_s: List[float] = []
        all_scan_s: List[float] = []
        all_cal_s: List[float] = []
        all_final_scan_s: List[float] = []
        all_desort_s: List[float] = []
        all_trial_total_s: List[float] = []

        exp_total = 0
        det_true_total = 0
        missed_total = 0
        fp_det_total = 0
        color_mismatch_total = 0
        clean_final_scans = 0
        total_leftovers = 0
        rec_attempted_blocks = 0
        rec_succeeded_blocks = 0

        gt_pos_errs: List[float] = []
        gt_ang_errs: List[float] = []
        fine_errs: List[float] = []
        fine_hits = 0
        fine_misses = 0

        tp = tn = fp = fn = 0
        tare_attempts = 0
        tare_successes = 0
        weigh_errors = 0
        all_mass_samples: List[Dict[str, Any]] = []
        mass_by_class: Dict[str, List[float]] = {}
        mass_by_color: Dict[str, List[float]] = {}
        repeat_deltas: List[float] = []

        pick_retries = 0
        drop_retries = 0
        pick_failures = 0
        staging_events = 0
        first_try_picks = 0
        total_pick_attempts = 0
        perfect_trials = 0

        cal_origins_x: List[float] = []
        cal_origins_y: List[float] = []
        cal_skews: List[float] = []
        cal_yaws: List[float] = []
        cal_rms: List[float] = []
        cal_markers_cnt: List[float] = []
        cal_modes: Dict[str, int] = {}

        all_events: List[Dict[str, Any]] = []
        per_trial_trends: List[Dict[str, Any]] = []

        for t in trials:
            ev = t.get("evaluation") or cls.evaluate_trial(t, cfg)
            tnum = int(t.get("trial_num", ev.get("trial_num", 0)))
            pick_actions = list(t.get("pick_actions") or [])
            recovery_actions = list(t.get("recovery_actions") or [])

            for pa in pick_actions:
                dur = pa.get("duration_s")
                if dur is not None and math.isfinite(float(dur)):
                    all_action_s.append(float(dur))
                if pa.get("fine_align_s") is not None:
                    all_fine_s.append(float(pa["fine_align_s"]))
                if pa.get("pick_tare_s") is not None:
                    all_pick_tare_s.append(float(pa["pick_tare_s"]))
                if pa.get("weigh_s") is not None:
                    all_weigh_s.append(float(pa["weigh_s"]))
                if pa.get("stack_s") is not None:
                    all_stack_s.append(float(pa["stack_s"]))

            # Recompute per-block placement times across trial
            per_blk: Dict[int, float] = {}
            succ_bids = set()
            for pa in pick_actions:
                bid = pa.get("block_id")
                if bid is not None and pa.get("duration_s") is not None:
                    per_blk[int(bid)] = per_blk.get(int(bid), 0.0) + float(pa["duration_s"])
                if bid is not None and pa.get("status") == "SUCCESS":
                    succ_bids.add(int(bid))
            trial_place_vals = [per_blk[b] for b in sorted(succ_bids) if b in per_blk]
            all_place_s.extend(trial_place_vals)

            phases = (ev.get("timing") or {}).get("phases_s") or {}
            if phases.get("calibration_s") is not None:
                all_cal_s.append(float(phases["calibration_s"]))
            if phases.get("scan_s") is not None:
                all_scan_s.append(float(phases["scan_s"]))
            if phases.get("sort_s") is not None:
                all_sort_s.append(float(phases["sort_s"]))
            if phases.get("final_scan_s") is not None:
                all_final_scan_s.append(float(phases["final_scan_s"]))
            if phases.get("total_trial_s") is not None:
                all_trial_total_s.append(float(phases["total_trial_s"]))
            ds_dur = (ev.get("timing") or {}).get("desort_duration_s")
            if ds_dur is not None:
                all_desort_s.append(float(ds_dur))

            exp_total += int(ev.get("expected_total", 0))
            det_true_total += int(ev.get("detected_true_count", 0))
            missed_total += int(ev.get("missed_count", 0))
            fp_det_total += int(ev.get("false_positive_count", 0))
            color_mismatch_total += int(ev.get("color_mismatch_count", 0))
            if ev.get("clean_final_scan"):
                clean_final_scans += 1
            leftover_cnt = int(ev.get("leftover_count", 0))
            total_leftovers += leftover_cnt
            if recovery_actions:
                rec_attempted_blocks += leftover_cnt
                rec_succeeded_blocks += int(ev.get("recovery_succeeded", 0))

            gt_m = ev.get("gt_matching") or {}
            for m in gt_m.get("matches") or []:
                gt_pos_errs.append(float(m["pos_err_mm"]))
                gt_ang_errs.append(float(m["angle_err_deg"]))

            mech = ev.get("mechanical") or {}
            fine_hits += int(mech.get("fine_align_hits", 0))
            fine_misses += int(mech.get("fine_align_misses", 0))
            pick_retries += int(mech.get("pick_retries", 0))
            drop_retries += int(mech.get("drop_retries", 0))
            pick_failures += int(mech.get("pick_failures", 0))
            staging_events += int(mech.get("staging_events", 0))

            for pa in pick_actions + recovery_actions:
                total_pick_attempts += 1
                if int(pa.get("pick_retries", 0) or 0) == 0 and pa.get("status") != "FAILED":
                    first_try_picks += 1
                if pa.get("fine_align_found") and pa.get("fine_residual_err_mm") is not None:
                    fine_errs.append(float(pa["fine_residual_err_mm"]))

            lc = ev.get("load_cell") or {}
            tp += int(lc.get("tp", 0))
            tn += int(lc.get("tn", 0))
            fp += int(lc.get("fp", 0))
            fn += int(lc.get("fn", 0))
            tare_attempts += int(lc.get("tare_attempts", 0))
            tare_successes += int(lc.get("tare_successes", 0))
            weigh_errors += int(lc.get("weigh_errors", 0))
            repeat_deltas.extend(lc.get("repeat_weigh_deltas_g") or [])

            trial_al_mass = None
            trial_plastic_masses: List[float] = []
            for w in lc.get("weighed_blocks") or []:
                mg = float(w["mass_g"])
                mcls = str(w["mass_class"]).lower()
                col = str(w["color"]).lower()
                all_mass_samples.append({"trial_num": tnum, **w})
                mass_by_class.setdefault(mcls, []).append(mg)
                mass_by_color.setdefault(col, []).append(mg)
                if mcls == "aluminum" and col == cfg.expected_aluminum_color.lower():
                    trial_al_mass = mg
                elif mcls != "aluminum":
                    trial_plastic_masses.append(mg)

            if ev.get("perfect_trial"):
                perfect_trials += 1

            cal = t.get("calibration") or {}
            if cal:
                mode = str(cal.get("calibration_mode", "unknown"))
                cal_modes[mode] = cal_modes.get(mode, 0) + 1
                if cal.get("cam_origin_x_mm") is not None:
                    cal_origins_x.append(float(cal["cam_origin_x_mm"]))
                if cal.get("cam_origin_y_mm") is not None:
                    cal_origins_y.append(float(cal["cam_origin_y_mm"]))
                if cal.get("cam_skew_deg") is not None:
                    cal_skews.append(float(cal["cam_skew_deg"]))
                if cal.get("plate_yaw_deg") is not None:
                    cal_yaws.append(float(cal["plate_yaw_deg"]))
                if cal.get("residual_rms_mm") is not None:
                    cal_rms.append(float(cal["residual_rms_mm"]))
                if cal.get("markers_detected") is not None:
                    cal_markers_cnt.append(float(len(cal["markers_detected"])))

            all_events.extend(ev.get("error_events") or [])
            t_place = _stats_summary(trial_place_vals)
            t_fine = (mech.get("fine_residual_err_mm") or {})
            per_trial_trends.append(
                {
                    "trial_num": tnum,
                    "median_place_s": t_place["median"],
                    "mean_place_s": t_place["mean"],
                    "min_place_s": t_place["min"],
                    "max_place_s": t_place["max"],
                    "sort_s": phases.get("sort_s"),
                    "scan_s": phases.get("scan_s"),
                    "desort_s": ds_dur,
                    "total_s": phases.get("total_trial_s"),
                    "detected": int(ev.get("cataloged_count", 0)),
                    "missed": int(ev.get("missed_count", 0)),
                    "leftovers": leftover_cnt,
                    "al_correct": bool(lc.get("al_correct", False)),
                    "al_mass_g": round(trial_al_mass, 2) if trial_al_mass is not None else None,
                    "plastic_median_g": round(float(np.median(trial_plastic_masses)), 2) if trial_plastic_masses else None,
                    "plastic_mean_g": round(float(np.mean(trial_plastic_masses)), 2) if trial_plastic_masses else None,
                    "fine_err_median_mm": t_fine.get("median"),
                    "fine_err_mean_mm": t_fine.get("mean"),
                    "retries": int(mech.get("pick_retries", 0)) + int(mech.get("drop_retries", 0)),
                    "perfect": bool(ev.get("perfect_trial", False)),
                }
            )

        n_trials = len(trials)
        det_acc = round(100.0 * det_true_total / exp_total, 2) if exp_total > 0 else None
        miss_rate = round(100.0 * missed_total / exp_total, 2) if exp_total > 0 else None
        clean_scan_pct = round(100.0 * clean_final_scans / n_trials, 2) if n_trials > 0 else None
        perfect_pct = round(100.0 * perfect_trials / n_trials, 2) if n_trials > 0 else None

        lc_total = tp + tn + fp + fn
        lc_acc = round(100.0 * (tp + tn) / lc_total, 2) if lc_total > 0 else None
        lc_prec = round(100.0 * tp / (tp + fp), 2) if (tp + fp) > 0 else None
        lc_rec = round(100.0 * tp / (tp + fn), 2) if (tp + fn) > 0 else None
        lc_spec = round(100.0 * tn / (tn + fp), 2) if (tn + fp) > 0 else None
        lc_f1 = (
            round(200.0 * tp / (2 * tp + fp + fn), 2)
            if (2 * tp + fp + fn) > 0
            else None
        )

        al_masses = mass_by_class.get("aluminum", [])
        plastic_masses = (
            mass_by_class.get("low_infill", [])
            + mass_by_class.get("med_infill", [])
            + mass_by_class.get("high_infill", [])
        )
        margin_g = (
            round(float(min(al_masses) - max(plastic_masses)), 2)
            if al_masses and plastic_masses
            else None
        )

        total_sort_time = sum(all_sort_s) if all_sort_s else 0.0
        cubes_per_min = (
            round(60.0 * len(all_place_s) / total_sort_time, 2)
            if total_sort_time > 0 and all_place_s
            else None
        )

        det_events = [e for e in all_events if e["category"] == "detection"]
        pick_events = [e for e in all_events if e["category"] == "pick"]
        fine_events = [e for e in all_events if e["category"] == "fine_align"]
        lc_events = [e for e in all_events if e["category"] == "load_cell"]
        cov_events = [e for e in all_events if e["category"] == "coverage"]
        all_error_events = det_events + pick_events + lc_events

        return {
            "trials_completed": n_trials,
            "timing": {
                "cube_placement_s": _stats_summary(all_place_s),
                "pick_action_s": _stats_summary(all_action_s),
                "fine_align_s": _stats_summary(all_fine_s),
                "pick_tare_s": _stats_summary(all_pick_tare_s),
                "weigh_s": _stats_summary(all_weigh_s),
                "stack_s": _stats_summary(all_stack_s),
                "calibration_s": _stats_summary(all_cal_s),
                "scan_s": _stats_summary(all_scan_s),
                "sort_s": _stats_summary(all_sort_s),
                "final_scan_s": _stats_summary(all_final_scan_s),
                "desort_s": _stats_summary(all_desort_s),
                "trial_total_s": _stats_summary(all_trial_total_s),
                "cubes_per_min": cubes_per_min,
            },
            "detection": {
                "expected_cubes": exp_total,
                "detected_cubes": det_true_total,
                "missed_cubes": missed_total,
                "false_positives": fp_det_total,
                "color_mismatches": color_mismatch_total,
                "detection_accuracy_pct": det_acc,
                "miss_rate_pct": miss_rate,
                "clean_final_scans": clean_final_scans,
                "clean_final_scan_rate_pct": clean_scan_pct,
                "total_leftovers": total_leftovers,
                "recovery_attempted_blocks": rec_attempted_blocks,
                "recovery_succeeded_blocks": rec_succeeded_blocks,
                "recovery_success_rate_pct": (
                    round(100.0 * rec_succeeded_blocks / rec_attempted_blocks, 2)
                    if rec_attempted_blocks > 0
                    else None
                ),
                "gt_pos_err_mm": _stats_summary(gt_pos_errs),
                "gt_angle_err_deg": _stats_summary(gt_ang_errs),
                "fine_align_hits": fine_hits,
                "fine_align_misses": fine_misses,
                "fine_align_hit_rate_pct": (
                    round(100.0 * fine_hits / (fine_hits + fine_misses), 2)
                    if (fine_hits + fine_misses) > 0
                    else None
                ),
                "fine_align_err_mm": _stats_summary(fine_errs),
            },
            "load_cell": {
                "tp": tp,
                "tn": tn,
                "fp": fp,
                "fn": fn,
                "accuracy_pct": lc_acc,
                "precision_pct": lc_prec,
                "recall_pct": lc_rec,
                "specificity_pct": lc_spec,
                "f1_pct": lc_f1,
                "fpr_pct": round(100.0 * fp / (fp + tn), 2) if (fp + tn) > 0 else None,
                "fnr_pct": round(100.0 * fn / (fn + tp), 2) if (fn + tp) > 0 else None,
                "decision_margin_g": margin_g,
                "tare_attempts": tare_attempts,
                "tare_successes": tare_successes,
                "tare_success_rate_pct": (
                    round(100.0 * tare_successes / tare_attempts, 2) if tare_attempts > 0 else None
                ),
                "weigh_error_count": weigh_errors,
                "repeat_weigh_delta_g": _stats_summary(repeat_deltas),
                "mass_by_class": {k: _stats_summary(v) for k, v in mass_by_class.items()},
                "mass_by_color": {k: _stats_summary(v) for k, v in mass_by_color.items()},
                "all_mass_samples": all_mass_samples,
            },
            "mechanical": {
                "total_pick_attempts": total_pick_attempts,
                "first_try_picks": first_try_picks,
                "first_try_pick_rate_pct": (
                    round(100.0 * first_try_picks / total_pick_attempts, 2)
                    if total_pick_attempts > 0
                    else None
                ),
                "total_pick_retries": pick_retries,
                "total_drop_retries": drop_retries,
                "total_pick_failures": pick_failures,
                "total_staging_events": staging_events,
                "perfect_trial_count": perfect_trials,
                "perfect_trial_rate_pct": perfect_pct,
            },
            "calibration": {
                "modes": cal_modes,
                "markers_count": _stats_summary(cal_markers_cnt),
                "cam_origin_x_mm": _stats_summary(cal_origins_x),
                "cam_origin_y_mm": _stats_summary(cal_origins_y),
                "cam_skew_deg": _stats_summary(cal_skews),
                "plate_yaw_deg": _stats_summary(cal_yaws),
                "residual_rms_mm": _stats_summary(cal_rms),
            },
            "trends": per_trial_trends,
            "heatmaps": {
                "workspace_x_mm": g_cfg.workspace_x_mm,
                "workspace_y_mm": g_cfg.workspace_y_mm,
                "layers": {
                    "all_errors": {
                        "events": all_error_events,
                        "grid": cls._build_heatmap_grid(all_error_events, g_cfg, mode="count"),
                    },
                    "detection": {
                        "events": det_events,
                        "grid": cls._build_heatmap_grid(det_events, g_cfg, mode="count"),
                    },
                    "pick": {
                        "events": pick_events,
                        "grid": cls._build_heatmap_grid(pick_events, g_cfg, mode="count"),
                    },
                    "fine_align": {
                        "events": fine_events,
                        "grid": cls._build_heatmap_grid(fine_events, g_cfg, mode="mean"),
                    },
                    "load_cell": {
                        "events": lc_events,
                        "grid": cls._build_heatmap_grid(lc_events, g_cfg, mode="count"),
                    },
                    "coverage": {
                        "events": cov_events,
                        "grid": cls._build_heatmap_grid(cov_events, g_cfg, mode="count"),
                    },
                },
            },
        }

    @staticmethod
    def generate_markdown_summary(suite: Dict[str, Any]) -> str:
        agg = suite.get("aggregate") or {}
        det = agg.get("detection") or {}
        lc = agg.get("load_cell") or {}
        tm = agg.get("timing") or {}
        place = tm.get("cube_placement_s") or {}
        mech = agg.get("mechanical") or {}

        lines = [
            f"# HUE-DINI Validation Suite Report: `{suite.get('suite_id')}`",
            "",
            f"- **Status**: `{suite.get('status')}`",
            f"- **Trials Completed**: `{suite.get('trials_completed')} / {suite.get('trials_target')}`",
            f"- **Started**: {suite.get('start_time')}",
            f"- **Duration**: {suite.get('duration_s')} s",
            "",
            "## 1. Key Validation Metrics",
            f"- **Detection Accuracy**: `{det.get('detection_accuracy_pct')}%` ({det.get('detected_cubes')}/{det.get('expected_cubes')}, missed={det.get('missed_cubes')}, FP={det.get('false_positives')})",
            f"- **Clean Final Scan Rate**: `{det.get('clean_final_scan_rate_pct')}%` ({det.get('clean_final_scans')}/{suite.get('trials_completed')}, total leftovers={det.get('total_leftovers')})",
            f"- **Load-Cell Aluminum Accuracy**: `{lc.get('accuracy_pct')}%` (TP={lc.get('tp')}, TN={lc.get('tn')}, FP={lc.get('fp')}, FN={lc.get('fn')}, F1={lc.get('f1_pct')}%)",
            f"- **Decision Margin (Min Al − Max Plastic)**: `{lc.get('decision_margin_g')} g`",
            f"- **Cube Placement Time (Median / Min / Max / P95 / Mean)**: `{place.get('median')} / {place.get('min')} / {place.get('max')} / {place.get('p95')} / {place.get('mean')} s`",
            f"- **Throughput**: `{tm.get('cubes_per_min')} cubes/min`",
            f"- **First-Try Pick Rate**: `{mech.get('first_try_pick_rate_pct')}%` (Pick retries={mech.get('total_pick_retries')}, Drop retries={mech.get('total_drop_retries')})",
            f"- **Perfect Trial Rate**: `{mech.get('perfect_trial_rate_pct')}%`",
            "",
            "## 2. Per-Trial Summary",
            "",
            "| Trial | Detected | Leftovers | Median Place (s) | Min / Max (s) | Al Correct | Al Mass (g) | Retries | Perfect |",
            "|---|---|---|---|---|---|---|---|---|",
        ]
        for tr in agg.get("trends") or []:
            med_val = tr.get("median_place_s") if tr.get("median_place_s") is not None else tr.get("mean_place_s")
            lines.append(
                f"| T{tr['trial_num']} | {tr['detected']} | {tr['leftovers']} | "
                f"{med_val} | {tr.get('min_place_s')} / {tr.get('max_place_s')} | "
                f"{'YES' if tr.get('al_correct') else 'NO'} | {tr.get('al_mass_g')} | "
                f"{tr.get('retries')} | {'YES' if tr.get('perfect') else 'NO'} |"
            )
        lines.append("")
        return "\n".join(lines)

    @staticmethod
    def generate_trials_csv(suite: Dict[str, Any]) -> str:
        buf = io.StringIO()
        writer = csv.writer(buf)
        writer.writerow([
            "trial_num", "detected", "missed", "leftovers", "median_place_s", "mean_place_s",
            "min_place_s", "max_place_s", "sort_s", "scan_s", "desort_s",
            "total_s", "al_correct", "al_mass_g", "plastic_median_g", "plastic_mean_g",
            "fine_err_median_mm", "fine_err_mean_mm", "retries", "perfect",
        ])
        for tr in (suite.get("aggregate") or {}).get("trends") or []:
            writer.writerow([
                tr.get("trial_num"),
                tr.get("detected"),
                tr.get("missed"),
                tr.get("leftovers"),
                tr.get("median_place_s"),
                tr.get("mean_place_s"),
                tr.get("min_place_s"),
                tr.get("max_place_s"),
                tr.get("sort_s"),
                tr.get("scan_s"),
                tr.get("desort_s"),
                tr.get("total_s"),
                tr.get("al_correct"),
                tr.get("al_mass_g"),
                tr.get("plastic_median_g"),
                tr.get("plastic_mean_g"),
                tr.get("fine_err_median_mm"),
                tr.get("fine_err_mean_mm"),
                tr.get("retries"),
                tr.get("perfect"),
            ])
        return buf.getvalue()

    @staticmethod
    def generate_cubes_csv(trials: Sequence[Dict[str, Any]]) -> str:
        buf = io.StringIO()
        writer = csv.writer(buf)
        writer.writerow([
            "trial_num", "phase", "block_id", "color", "target_x_mm", "target_y_mm",
            "refined_x_mm", "refined_y_mm", "fine_align_found", "fine_residual_err_mm",
            "measured_mass_g", "mass_class", "duration_s", "fine_align_s",
            "pick_tare_s", "weigh_s", "stack_s", "pick_retries", "drop_retries",
            "stack_zone", "status",
        ])
        for t in trials:
            tnum = t.get("trial_num")
            for phase_name, acts in (
                ("primary", t.get("pick_actions") or []),
                ("recovery", t.get("recovery_actions") or []),
            ):
                for pa in acts:
                    writer.writerow([
                        tnum,
                        phase_name,
                        pa.get("block_id"),
                        pa.get("color"),
                        pa.get("target_plate_x"),
                        pa.get("target_plate_y"),
                        pa.get("refined_plate_x"),
                        pa.get("refined_plate_y"),
                        pa.get("fine_align_found"),
                        pa.get("fine_residual_err_mm"),
                        pa.get("measured_mass_g"),
                        pa.get("mass_class"),
                        pa.get("duration_s"),
                        pa.get("fine_align_s"),
                        pa.get("pick_tare_s"),
                        pa.get("weigh_s"),
                        pa.get("stack_s"),
                        pa.get("pick_retries"),
                        pa.get("drop_retries"),
                        pa.get("stack_zone"),
                        pa.get("status"),
                    ])
        return buf.getvalue()


class ValidationSuiteStore:
    """Thread-safe disk store for validation suites, per-trial JSONs, stitched JPEGs, and human reviews."""

    def __init__(self, base_dir: Optional[Path] = None):
        if base_dir is None:
            self.base_dir = Path(__file__).resolve().parent.parent / "validation_runs"
        else:
            self.base_dir = Path(base_dir)
        self.base_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()

    def _suite_dir(self, suite_id: str) -> Path:
        sid = _safe_id(suite_id)
        return self.base_dir / sid

    def create_suite(self, config: ValidationConfig, mock_hardware: bool = False) -> Dict[str, Any]:
        with self._lock:
            now = datetime.now()
            suite_id = f"suite_{now.strftime('%Y%m%d_%H%M%S')}"
            sdir = self._suite_dir(suite_id)
            suffix = 1
            while sdir.exists():
                suite_id = f"suite_{now.strftime('%Y%m%d_%H%M%S')}_{suffix}"
                sdir = self._suite_dir(suite_id)
                suffix += 1
            (sdir / "trials").mkdir(parents=True, exist_ok=True)

            summary = {
                "suite_id": suite_id,
                "start_time": now.isoformat(),
                "start_epoch": time.time(),
                "end_time": None,
                "duration_s": 0.0,
                "mock_hardware": bool(mock_hardware),
                "status": "RUNNING",
                "config": config.to_dict(),
                "trials_target": config.num_trials,
                "trials_completed": 0,
                "trials_index": [],
                "aggregate": None,
                "error": None,
            }
            (sdir / "suite_summary.json").write_text(
                json.dumps(summary, indent=2), encoding="utf-8"
            )
            return summary

    def save_trial(
        self,
        suite_id: str,
        trial_data: Dict[str, Any],
        images: Optional[Dict[str, np.ndarray]] = None,
    ) -> Path:
        with self._lock:
            sdir = self._suite_dir(suite_id)
            tnum = int(trial_data["trial_num"])
            tdir = sdir / "trials"
            tdir.mkdir(parents=True, exist_ok=True)

            img_rel_paths: Dict[str, str] = dict(trial_data.get("images") or {})
            if images:
                for kind, img in images.items():
                    if kind not in VALID_IMAGE_KINDS or img is None:
                        continue
                    fname = f"trial_{tnum:03d}_{kind}.jpg"
                    CourseMosaicStitcher.save_jpeg(img, tdir / fname)
                    img_rel_paths[kind] = fname
            trial_data["images"] = img_rel_paths

            tpath = tdir / f"trial_{tnum:03d}.json"
            tpath.write_text(json.dumps(trial_data, indent=2), encoding="utf-8")
            return tpath

    def update_suite_summary(
        self,
        suite_id: str,
        summary: Dict[str, Any],
        trials: Sequence[Dict[str, Any]],
    ) -> None:
        with self._lock:
            sdir = self._suite_dir(suite_id)
            sdir.mkdir(parents=True, exist_ok=True)
            (sdir / "suite_summary.json").write_text(
                json.dumps(summary, indent=2), encoding="utf-8"
            )
            (sdir / "suite_summary.md").write_text(
                ValidationAnalytics.generate_markdown_summary(summary),
                encoding="utf-8",
            )
            (sdir / "trials.csv").write_text(
                ValidationAnalytics.generate_trials_csv(summary),
                encoding="utf-8",
            )
            (sdir / "cubes.csv").write_text(
                ValidationAnalytics.generate_cubes_csv(trials),
                encoding="utf-8",
            )

    def list_suites(self) -> List[Dict[str, Any]]:
        with self._lock:
            if not self.base_dir.exists():
                return []
            out: List[Dict[str, Any]] = []
            for sdir in sorted(self.base_dir.glob("suite_*"), reverse=True)[:40]:
                spath = sdir / "suite_summary.json"
                if not spath.is_file():
                    continue
                try:
                    data = json.loads(spath.read_text(encoding="utf-8"))
                    agg = data.get("aggregate") or {}
                    det = agg.get("detection") or {}
                    lc = agg.get("load_cell") or {}
                    tm = agg.get("timing") or {}
                    place = tm.get("cube_placement_s") or {}
                    out.append(
                        {
                            "suite_id": data.get("suite_id", sdir.name),
                            "start_time": data.get("start_time", ""),
                            "duration_s": data.get("duration_s", 0.0),
                            "status": data.get("status", "UNKNOWN"),
                            "mock_hardware": bool(data.get("mock_hardware", False)),
                            "trials_target": data.get("trials_target", 0),
                            "trials_completed": data.get("trials_completed", 0),
                            "detection_accuracy_pct": det.get("detection_accuracy_pct"),
                            "aluminum_accuracy_pct": lc.get("accuracy_pct"),
                            "median_place_s": place.get("median"),
                            "mean_place_s": place.get("mean"),
                            "clean_final_scan_rate_pct": det.get("clean_final_scan_rate_pct"),
                        }
                    )
                except Exception:
                    continue
            return out

    def get_suite(self, suite_id: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            try:
                spath = self._suite_dir(suite_id) / "suite_summary.json"
            except ValueError:
                return None
            if not spath.is_file():
                return None
            try:
                data = json.loads(spath.read_text(encoding="utf-8"))
                # Backfill median_place_s on older cached suites so UI charts & tooltips show true medians
                trends = (data.get("aggregate") or {}).get("trends") or []
                for tr in trends:
                    if tr.get("median_place_s") is None and tr.get("trial_num") is not None:
                        t_obj = self.get_trial(suite_id, int(tr["trial_num"]))
                        if t_obj:
                            med = ((t_obj.get("evaluation") or {}).get("timing") or {}).get("placement_s", {}).get("median")
                            if med is not None:
                                tr["median_place_s"] = med
                return data
            except Exception:
                return None

    def delete_suite(self, suite_id: str) -> bool:
        with self._lock:
            try:
                sdir = self._suite_dir(suite_id)
            except ValueError:
                return False
            if not sdir.is_dir():
                return False
            shutil.rmtree(sdir)
            return True

    def get_suite_file(self, suite_id: str, filename: str) -> Optional[Path]:
        with self._lock:
            try:
                sdir = self._suite_dir(suite_id)
            except ValueError:
                return None
            if filename not in ("suite_summary.json", "suite_summary.md", "trials.csv", "cubes.csv"):
                return None
            target = sdir / filename
            return target if target.is_file() else None

    def get_trial(self, suite_id: str, trial_num: int) -> Optional[Dict[str, Any]]:
        with self._lock:
            try:
                tpath = self._suite_dir(suite_id) / "trials" / f"trial_{int(trial_num):03d}.json"
            except (ValueError, TypeError):
                return None
            if not tpath.is_file():
                return None
            try:
                return json.loads(tpath.read_text(encoding="utf-8"))
            except Exception:
                return None

    def get_trial_image_path(self, suite_id: str, trial_num: int, kind: str) -> Optional[Path]:
        if kind not in VALID_IMAGE_KINDS:
            return None
        with self._lock:
            try:
                ipath = self._suite_dir(suite_id) / "trials" / f"trial_{int(trial_num):03d}_{kind}.jpg"
            except (ValueError, TypeError):
                return None
            return ipath if ipath.is_file() else None

    def save_human_review(
        self,
        suite_id: str,
        trial_num: int,
        verified: bool,
        verdict: str,
        notes: str,
    ) -> Optional[Dict[str, Any]]:
        with self._lock:
            trial = self.get_trial(suite_id, trial_num)
            if trial is None:
                return None
            review = {
                "verified": bool(verified),
                "verdict": str(verdict or "unreviewed"),
                "notes": str(notes or "")[:2000],
                "reviewed_at": datetime.now().isoformat(),
            }
            trial["human_review"] = review
            self.save_trial(suite_id, trial)

            # Update suite index badge so UI shows review state immediately
            summary = self.get_suite(suite_id)
            if summary is not None:
                for entry in summary.get("trials_index") or []:
                    if int(entry.get("trial_num", -1)) == int(trial_num):
                        entry["human_review"] = review
                spath = self._suite_dir(suite_id) / "suite_summary.json"
                spath.write_text(json.dumps(summary, indent=2), encoding="utf-8")
            return review
