"""OpenCV vision pipeline for robust line detection and heading estimation."""

from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np

from .config import VisionConfig


@dataclass
class BandDetection:
    """Line detection result inside a single horizontal ROI band."""

    y_start: int
    y_end: int
    weight: float
    cx: Optional[float]
    cy: Optional[float]
    area: float


@dataclass
class VisionResult:
    """Structured output of processing a single camera frame."""

    line_detected: bool
    lateral_error: float  # Normalized in [-1.0, 1.0]; negative => line is left
    heading_error: float  # Normalized slope/angle term in [-1.0, 1.0]
    combined_error: float  # Weighted tracking error fed to PID
    confidence: float  # Fraction of ROI bands with valid detections [0.0, 1.0]
    recovery_direction: int  # -1 (left) or +1 (right) when line is lost
    bands: List[BandDetection]
    binary_mask: np.ndarray
    annotated_frame: np.ndarray


class LineVisionProcessor:
    """Detects track lines across multiple lookahead ROI bands with lighting resilience."""

    def __init__(self, config: Optional[VisionConfig] = None) -> None:
        self.config = config or VisionConfig()
        self._last_direction: int = 1
        self._last_cx: float = self.config.frame_width / 2.0
        self._clahe = cv2.createCLAHE(clipLimit=2.2, tileGridSize=(8, 8))
        self._warp_matrix: Optional[np.ndarray] = None
        self._warp_size: Optional[Tuple[int, int]] = None

    def reset(self) -> None:
        """Reset temporal tracking state."""
        self._last_direction = 1
        self._last_cx = self.config.frame_width / 2.0

    def _ensure_warp_matrix(self, width: int, height: int) -> np.ndarray:
        """Compute trapezoid-to-bird's-eye homography once for the given frame size."""
        if self._warp_matrix is not None and self._warp_size == (width, height):
            return self._warp_matrix

        src = np.float32(
            [
                [width * 0.16, height * 0.35],
                [width * 0.84, height * 0.35],
                [width * 0.98, height * 0.98],
                [width * 0.02, height * 0.98],
            ]
        )
        dst = np.float32(
            [
                [width * 0.15, 0.0],
                [width * 0.85, 0.0],
                [width * 0.85, float(height)],
                [width * 0.15, float(height)],
            ]
        )
        self._warp_matrix = cv2.getPerspectiveTransform(src, dst)
        self._warp_size = (width, height)
        return self._warp_matrix

    def preprocess(self, frame: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Convert BGR frame to bird's-eye (optional) and cleaned binary line mask."""
        h, w = frame.shape[:2]
        if (w, h) != (self.config.frame_width, self.config.frame_height):
            frame = cv2.resize(
                frame, (self.config.frame_width, self.config.frame_height)
            )
            h, w = frame.shape[:2]

        work = frame
        if self.config.use_perspective_warp:
            M = self._ensure_warp_matrix(w, h)
            work = cv2.warpPerspective(
                frame, M, (w, h), borderMode=cv2.BORDER_REPLICATE
            )

        gray = cv2.cvtColor(work, cv2.COLOR_BGR2GRAY)
        if self.config.use_clahe:
            gray = self._clahe.apply(gray)

        k = max(3, self.config.blur_kernel | 1)
        blurred = cv2.GaussianBlur(gray, (k, k), 0)

        block_size = max(3, self.config.adaptive_block_size | 1)
        is_dark = self.config.line_polarity == "dark"
        thresh_type = cv2.THRESH_BINARY_INV if is_dark else cv2.THRESH_BINARY
        # For dark lines: pixel < mean - C. For light lines: pixel > mean + C.
        adaptive_c = self.config.adaptive_c if is_dark else -self.config.adaptive_c

        # Guard against uniform/low-contrast frames with no visible line
        if float(np.std(blurred)) < 6.0:
            return work, np.zeros((h, w), dtype=np.uint8)

        # Combine adaptive threshold (handles shadows/gradients) with Otsu global
        # threshold (prevents false noise on uniform backgrounds without lines).
        adaptive = cv2.adaptiveThreshold(
            blurred,
            255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            thresh_type,
            block_size,
            adaptive_c,
        )
        _, otsu = cv2.threshold(blurred, 0, 255, thresh_type + cv2.THRESH_OTSU)
        mask = cv2.bitwise_and(adaptive, otsu)

        mk = max(3, self.config.morph_kernel_size | 1)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (mk, mk))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        return work, mask

    def process(self, frame: np.ndarray) -> VisionResult:
        """Run full line detection, multi-band centroid tracking, and HUD annotation."""
        warped, mask = self.preprocess(frame)
        h, w = mask.shape[:2]
        center_x = w / 2.0

        bands_rev: List[BandDetection] = []
        weighted_cx_sum = 0.0
        weight_sum = 0.0
        valid_points_rev: List[Tuple[float, float]] = []

        # Track from Near (bottom) to Far (top) so each band follows the same
        # branch continuously instead of jumping across hairpin return lanes.
        anchor_cx = self._last_cx
        max_jump = 0.42 * w

        for y_start_f, y_end_f, weight in reversed(self.config.roi_bands):
            y0 = max(0, min(h - 1, int(y_start_f * h)))
            y1 = max(y0 + 1, min(h, int(y_end_f * h)))
            roi = mask[y0:y1, :]
            roi_area = float((y1 - y0) * w)

            contours, _ = cv2.findContours(
                roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            candidates: List[Tuple[float, float, float]] = []
            for cnt in contours:
                area = float(cv2.contourArea(cnt))
                if self.config.min_contour_area <= area <= 0.65 * roi_area:
                    moments = cv2.moments(cnt)
                    if moments["m00"] > 1e-5:
                        cx = moments["m10"] / moments["m00"]
                        cy = y0 + (moments["m01"] / moments["m00"])
                        candidates.append((cx, cy, area))

            best_cx: Optional[float] = None
            best_cy: Optional[float] = None
            best_area = 0.0

            if candidates:
                # Filter candidates within continuity gate of lower band / last cx
                gated = [c for c in candidates if abs(c[0] - anchor_cx) <= max_jump]
                pool = gated if gated else (candidates if not valid_points_rev else [])
                if pool:
                    # Prefer closest centroid to anchor; break ties by area
                    chosen = min(pool, key=lambda c: (abs(c[0] - anchor_cx), -c[2]))
                    best_cx, best_cy, best_area = chosen
                    anchor_cx = best_cx

            bands_rev.append(
                BandDetection(
                    y_start=y0,
                    y_end=y1,
                    weight=weight,
                    cx=best_cx,
                    cy=best_cy,
                    area=best_area,
                )
            )

            if best_cx is not None and best_cy is not None:
                weighted_cx_sum += best_cx * weight
                weight_sum += weight
                valid_points_rev.append((best_cx, best_cy))

        bands = list(reversed(bands_rev))
        valid_points = list(reversed(valid_points_rev))

        line_detected = weight_sum > 0.0
        confidence = (
            len(valid_points) / float(len(self.config.roi_bands))
            if self.config.roi_bands
            else 0.0
        )

        if line_detected:
            target_cx = weighted_cx_sum / weight_sum
            self._last_cx = valid_points[-1][0]
            lateral_error = float(np.clip((target_cx - center_x) / center_x, -1.0, 1.0))

            heading_error = 0.0
            if len(valid_points) >= 2:
                # Compare top-most (far) centroid with bottom-most (near) centroid
                far_cx, far_cy = valid_points[0]
                near_cx, near_cy = valid_points[-1]
                dy = max(1.0, near_cy - far_cy)
                dx = far_cx - near_cx  # Positive means curve bends right ahead
                heading_error = float(np.clip(dx / dy, -1.0, 1.0))

            hw = float(np.clip(self.config.heading_weight, 0.0, 0.8))
            combined_error = float(
                np.clip((1.0 - hw) * lateral_error + hw * heading_error, -1.0, 1.0)
            )
            if abs(combined_error) > 0.03:
                self._last_direction = -1 if combined_error < 0 else 1
        else:
            lateral_error = float(self._last_direction)
            heading_error = 0.0
            combined_error = float(self._last_direction)

        annotated = self._draw_overlay(
            warped, mask, bands, line_detected, lateral_error, heading_error, combined_error
        )

        return VisionResult(
            line_detected=line_detected,
            lateral_error=lateral_error,
            heading_error=heading_error,
            combined_error=combined_error,
            confidence=confidence,
            recovery_direction=self._last_direction,
            bands=bands,
            binary_mask=mask,
            annotated_frame=annotated,
        )

    def _draw_overlay(
        self,
        frame: np.ndarray,
        mask: np.ndarray,
        bands: List[BandDetection],
        line_detected: bool,
        lateral_error: float,
        heading_error: float,
        combined_error: float,
    ) -> np.ndarray:
        """Render ROI bands, centroids, center reference, and binary mask preview."""
        vis = frame.copy()
        h, w = vis.shape[:2]
        cx_ref = w // 2

        # Center reference line
        cv2.line(vis, (cx_ref, 0), (cx_ref, h), (255, 200, 0), 1, cv2.LINE_AA)

        pts: List[Tuple[int, int]] = []
        for band in bands:
            color = (0, 220, 120) if band.cx is not None else (0, 80, 220)
            cv2.rectangle(vis, (4, band.y_start), (w - 4, band.y_end), color, 1)
            if band.cx is not None and band.cy is not None:
                px, py = int(round(band.cx)), int(round(band.cy))
                pts.append((px, py))
                cv2.circle(vis, (px, py), 6, (0, 255, 0), -1, cv2.LINE_AA)
                cv2.line(vis, (cx_ref, py), (px, py), (0, 255, 255), 2, cv2.LINE_AA)

        if len(pts) >= 2:
            for i in range(len(pts) - 1):
                cv2.line(vis, pts[i], pts[i + 1], (255, 80, 255), 2, cv2.LINE_AA)

        # Picture-in-picture binary mask in top-right corner
        pip_w, pip_h = w // 4, h // 4
        mask_bgr = cv2.cvtColor(cv2.resize(mask, (pip_w, pip_h)), cv2.COLOR_GRAY2BGR)
        vis[8 : 8 + pip_h, w - pip_w - 8 : w - 8] = mask_bgr
        cv2.rectangle(
            vis, (w - pip_w - 8, 8), (w - 8, 8 + pip_h), (200, 200, 200), 1
        )

        status_text = (
            f"TRACKING | err={combined_error:+.2f} (lat={lateral_error:+.2f}, hdg={heading_error:+.2f})"
            if line_detected
            else f"LINE LOST | searching dir={'RIGHT' if self._last_direction > 0 else 'LEFT'}"
        )
        status_color = (0, 255, 140) if line_detected else (0, 90, 255)
        cv2.rectangle(vis, (0, 0), (w - pip_w - 16, 34), (20, 24, 30), -1)
        cv2.putText(
            vis,
            status_text,
            (10, 23),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            status_color,
            1,
            cv2.LINE_AA,
        )
        return vis
