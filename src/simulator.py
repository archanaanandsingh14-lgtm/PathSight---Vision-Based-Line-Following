"""Closed-loop kinematic track simulator with synthetic perspective camera."""

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from .config import SimulatorConfig


@dataclass
class RobotPose:
    """2D robot state in world coordinates."""

    x: float
    y: float
    theta: float  # Radians; 0 points +X, pi/2 points +Y


class TrackSimulator:
    """Simulates a differential-drive robot carrying a tilted forward camera."""

    WORLD_W = 1200
    WORLD_H = 900

    def __init__(self, config: Optional[SimulatorConfig] = None) -> None:
        self.config = config or SimulatorConfig()
        self.waypoints: List[Tuple[float, float]] = []
        self.track_img: np.ndarray = np.zeros(
            (self.WORLD_H, self.WORLD_W, 3), dtype=np.uint8
        )
        self.pose = RobotPose(600.0, 450.0, 0.0)
        self.trail: List[Tuple[int, int]] = []
        self._rng = np.random.default_rng(42)
        self.load_track(self.config.track_name)

    def load_track(self, track_name: str) -> None:
        """Generate track polyline, render arena mat, and place robot on start tangent."""
        self.config.track_name = track_name
        self.waypoints = self._build_waypoints(track_name)
        self.track_img = self._render_world_mat(
            self.waypoints, dashed=(track_name == "dashed")
        )
        self.reset_pose()

    def reset_pose(self) -> None:
        """Place the robot at waypoint 0 aligned with the track direction."""
        p0 = self.waypoints[0]
        p1 = self.waypoints[1]
        theta = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        self.pose = RobotPose(x=p0[0], y=p0[1], theta=theta)
        self.trail = [(int(round(p0[0])), int(round(p0[1])))]

    def _build_waypoints(self, name: str) -> List[Tuple[float, float]]:
        cx, cy = self.WORLD_W / 2.0, self.WORLD_H / 2.0
        pts: List[Tuple[float, float]] = []
        n = 480

        if name == "oval":
            for i in range(n):
                t = 2.0 * math.pi * i / n
                pts.append((cx + 390.0 * math.cos(t), cy + 250.0 * math.sin(t)))
        elif name == "hairpin":
            # Distinct outer loop with two clear U-turn hairpin lobes (clean lane separation)
            for i in range(n):
                t = 2.0 * math.pi * i / n
                x = cx + 395.0 * math.cos(t) + 75.0 * math.cos(3.0 * t)
                y = cy + 265.0 * math.sin(t) - 65.0 * math.sin(3.0 * t)
                pts.append((x, y))
        else:
            # "circuit" or "dashed": smooth S-curves and rounded corners (no sharp pinch cusps)
            for i in range(n):
                t = 2.0 * math.pi * i / n
                x = cx + 385.0 * math.cos(t) + 45.0 * math.sin(2.0 * t)
                y = cy + 245.0 * math.sin(t) + 50.0 * math.cos(3.0 * t)
                pts.append((x, y))
        return pts

    def _render_world_mat(
        self, waypoints: List[Tuple[float, float]], dashed: bool = False
    ) -> np.ndarray:
        """Render clean off-white track surface with black line tape."""
        img = np.full((self.WORLD_H, self.WORLD_W, 3), 238, dtype=np.uint8)

        # Subtle tile grid texture for realism
        for gx in range(0, self.WORLD_W, 120):
            cv2.line(img, (gx, 0), (gx, self.WORLD_H), (228, 228, 228), 1)
        for gy in range(0, self.WORLD_H, 120):
            cv2.line(img, (0, gy), (self.WORLD_W, gy), (228, 228, 228), 1)

        arr = np.array(waypoints, dtype=np.int32)
        if not dashed:
            cv2.polylines(img, [arr], isClosed=True, color=(22, 22, 22), thickness=22)
        else:
            total = len(waypoints)
            seg_len = 14
            gap_len = 5
            i = 0
            while i < total:
                end = min(total - 1, i + seg_len)
                seg = np.array(waypoints[i : end + 1], dtype=np.int32)
                if len(seg) >= 2:
                    cv2.polylines(
                        img, [seg], isClosed=False, color=(22, 22, 22), thickness=22
                    )
                i += seg_len + gap_len
        return img

    def render_camera_frame(self, width: int = 640, height: int = 480) -> np.ndarray:
        """Sample a tilted forward-looking camera view from the robot's current pose."""
        # Build trapezoid patch in front of the robot in world coordinates
        cos_t = math.cos(self.pose.theta)
        sin_t = math.sin(self.pose.theta)
        # Forward vector (cos_t, sin_t), Right vector (-sin_t, cos_t)
        near_d = 18.0
        far_d = near_d + self.config.camera_lookahead_px * 1.95
        half_near = self.config.camera_fov_width * 0.48
        half_far = self.config.camera_fov_width * 0.92

        def world_pt(fwd: float, right: float) -> List[float]:
            wx = self.pose.x + fwd * cos_t - right * sin_t
            wy = self.pose.y + fwd * sin_t + right * cos_t
            return [wx, wy]

        # Note: in image coords (+Y down), "left" in robot view is +right if theta=0?
        # Wait: fwd=(cos, sin). Turning +theta rotates clockwise in image coords (+X right, +Y down).
        # Left of robot heading is (-sin, cos) * -1 = (sin, -cos) => right=-1.
        src_pts = np.float32(
            [
                world_pt(far_d, -half_far),   # Top-left of camera view
                world_pt(far_d, half_far),    # Top-right of camera view
                world_pt(near_d, half_near),  # Bottom-right
                world_pt(near_d, -half_near), # Bottom-left
            ]
        )
        dst_pts = np.float32(
            [
                [0.0, 0.0],
                [float(width), 0.0],
                [float(width), float(height)],
                [0.0, float(height)],
            ]
        )

        M = cv2.getPerspectiveTransform(src_pts, dst_pts)
        cam = cv2.warpPerspective(
            self.track_img,
            M,
            (width, height),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_REPLICATE,
        )

        # Apply simulated uneven overhead lighting / shadow gradient
        if self.config.shadow_intensity > 0.01:
            x_grad = np.linspace(-1.0, 1.0, width, dtype=np.float32)
            y_grad = np.linspace(0.7, 1.0, height, dtype=np.float32)[:, None]
            # Smooth diagonal illumination field
            illum = 1.0 - self.config.shadow_intensity * (
                0.5 * (1.0 + np.sin(x_grad * 1.7 + self.pose.x * 0.01)) * y_grad
            )
            cam = np.clip(cam.astype(np.float32) * illum[:, :, None], 0, 255).astype(
                np.uint8
            )

        if self.config.noise_std > 0.1:
            noise = self._rng.normal(0.0, self.config.noise_std, cam.shape).astype(
                np.float32
            )
            cam = np.clip(cam.astype(np.float32) + noise, 0, 255).astype(np.uint8)

        return cam

    def step_kinematics(self, left_pwm: int, right_pwm: int) -> None:
        """Advance robot pose using differential-drive kinematics."""
        l_norm = max(-1.0, min(1.0, left_pwm / 255.0))
        r_norm = max(-1.0, min(1.0, right_pwm / 255.0))

        v = 0.5 * (l_norm + r_norm) * self.config.robot_speed_px * 1.5
        # In image coordinates (+Y down), positive angular rate turns right (clockwise)
        omega = (l_norm - r_norm) * self.config.max_angular_rate * 1.35

        self.pose.theta = (self.pose.theta + omega) % (2.0 * math.pi)
        self.pose.x = float(
            np.clip(
                self.pose.x + v * math.cos(self.pose.theta), 20.0, self.WORLD_W - 20.0
            )
        )
        self.pose.y = float(
            np.clip(
                self.pose.y + v * math.sin(self.pose.theta), 20.0, self.WORLD_H - 20.0
            )
        )
        self.trail.append((int(round(self.pose.x)), int(round(self.pose.y))))
        if len(self.trail) > 1500:
            self.trail = self.trail[-1500:]

    def cross_track_error_px(self) -> float:
        """Compute minimum Euclidean distance from robot center to track centerline."""
        pts = np.array(self.waypoints, dtype=np.float32)
        dx = pts[:, 0] - self.pose.x
        dy = pts[:, 1] - self.pose.y
        dists = np.sqrt(dx * dx + dy * dy)
        return float(np.min(dists))

    def render_minimap(self, size: Tuple[int, int] = (400, 300)) -> np.ndarray:
        """Render top-down arena map with robot trail and heading indicator."""
        canvas = self.track_img.copy()
        if len(self.trail) >= 2:
            trail_arr = np.array(self.trail, dtype=np.int32)
            cv2.polylines(
                canvas, [trail_arr], isClosed=False, color=(235, 110, 30), thickness=4
            )

        rx, ry = int(round(self.pose.x)), int(round(self.pose.y))
        hx = int(round(self.pose.x + 28 * math.cos(self.pose.theta)))
        hy = int(round(self.pose.y + 28 * math.sin(self.pose.theta)))
        cv2.circle(canvas, (rx, ry), 14, (20, 180, 40), -1, cv2.LINE_AA)
        cv2.arrowedLine(
            canvas, (rx, ry), (hx, hy), (0, 255, 255), 4, cv2.LINE_AA, tipLength=0.35
        )
        return cv2.resize(canvas, size)
