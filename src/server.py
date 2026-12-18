"""Zero-dependency HTTP server for the live Vision Line Follower dashboard."""

import base64
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict

import cv2

from .config import MotorConfig, PIDConfig, SimulatorConfig, VisionConfig
from .motor import DifferentialDriveMixer
from .pid import PIDController
from .simulator import TrackSimulator
from .vision import LineVisionProcessor

WEB_DIR = Path(__file__).resolve().parent.parent / "web"


class SimulationSession:
    """Thread-safe closed-loop simulation state for interactive web control."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.vision_cfg = VisionConfig(use_perspective_warp=True)
        self.pid_cfg = PIDConfig()
        self.motor_cfg = MotorConfig()
        self.sim_cfg = SimulatorConfig()

        self.vision = LineVisionProcessor(self.vision_cfg)
        self.pid = PIDController(self.pid_cfg)
        self.mixer = DifferentialDriveMixer(self.motor_cfg)
        self.sim = TrackSimulator(self.sim_cfg)
        self.paused = False
        self.step_count = 0
        self.last_payload: Dict[str, Any] = {}

    def apply_config(self, body: Dict[str, Any]) -> Dict[str, Any]:
        with self.lock:
            if "track" in body and body["track"] in {
                "oval",
                "circuit",
                "hairpin",
                "dashed",
            }:
                if body["track"] != self.sim_cfg.track_name:
                    self.sim.load_track(str(body["track"]))
                    self.pid.reset()
                    self.step_count = 0
            if "kp" in body or "ki" in body or "kd" in body:
                self.pid.update_gains(
                    float(body.get("kp", self.pid.config.kp)),
                    float(body.get("ki", self.pid.config.ki)),
                    float(body.get("kd", self.pid.config.kd)),
                )
            if "base_speed" in body:
                self.motor_cfg.base_speed = max(
                    40, min(240, int(body["base_speed"]))
                )
            if "shadow_intensity" in body:
                self.sim_cfg.shadow_intensity = max(
                    0.0, min(0.6, float(body["shadow_intensity"]))
                )
            if "use_perspective_warp" in body:
                self.vision_cfg.use_perspective_warp = bool(
                    body["use_perspective_warp"]
                )
            if "paused" in body:
                self.paused = bool(body["paused"])
            if body.get("reset"):
                self.sim.reset_pose()
                self.pid.reset()
                self.step_count = 0
            return self.get_config_dict()

    def get_config_dict(self) -> Dict[str, Any]:
        return {
            "track": self.sim_cfg.track_name,
            "kp": self.pid.config.kp,
            "ki": self.pid.config.ki,
            "kd": self.pid.config.kd,
            "base_speed": self.motor_cfg.base_speed,
            "shadow_intensity": self.sim_cfg.shadow_intensity,
            "use_perspective_warp": self.vision_cfg.use_perspective_warp,
            "paused": self.paused,
        }

    def step_and_snapshot(self) -> Dict[str, Any]:
        with self.lock:
            if not self.paused or not self.last_payload:
                t0 = time.perf_counter()
                raw = self.sim.render_camera_frame(
                    self.vision_cfg.frame_width, self.vision_cfg.frame_height
                )
                vres = self.vision.process(raw)
                pid_out = self.pid.compute(vres.combined_error, dt=1.0)
                cmd = self.mixer.mix(
                    pid_out, vres.line_detected, vres.recovery_direction
                )
                if not self.paused:
                    self.sim.step_kinematics(cmd.left_pwm, cmd.right_pwm)
                    self.step_count += 1
                dt_ms = (time.perf_counter() - t0) * 1000.0

                _, hud_buf = cv2.imencode(
                    ".jpg", vres.annotated_frame, [cv2.IMWRITE_JPEG_QUALITY, 82]
                )
                minimap = self.sim.render_minimap((440, 330))
                _, map_buf = cv2.imencode(
                    ".jpg", minimap, [cv2.IMWRITE_JPEG_QUALITY, 85]
                )

                tel = self.pid.last_telemetry
                self.last_payload = {
                    "step": self.step_count,
                    "config": self.get_config_dict(),
                    "vision": {
                        "line_detected": vres.line_detected,
                        "lateral_error": round(vres.lateral_error, 4),
                        "heading_error": round(vres.heading_error, 4),
                        "combined_error": round(vres.combined_error, 4),
                        "confidence": round(vres.confidence, 2),
                    },
                    "pid": {
                        "p": round(tel.p_term, 4),
                        "i": round(tel.i_term, 4),
                        "d": round(tel.d_term, 4),
                        "output": round(tel.output, 4),
                    },
                    "motor": {
                        "left_pwm": cmd.left_pwm,
                        "right_pwm": cmd.right_pwm,
                        "mode": cmd.mode,
                    },
                    "metrics": {
                        "cte_px": round(self.sim.cross_track_error_px(), 2),
                        "latency_ms": round(dt_ms, 2),
                        "fps": round(1000.0 / max(0.01, dt_ms), 1),
                    },
                    "hud_jpeg": base64.b64encode(hud_buf.tobytes()).decode("ascii"),
                    "map_jpeg": base64.b64encode(map_buf.tobytes()).decode("ascii"),
                }
            return self.last_payload


def make_handler(session: SimulationSession):
    class DashboardHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, code: int, payload: Dict[str, Any]) -> None:
            raw = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self) -> None:
            if self.path == "/" or self.path == "/index.html":
                html_path = WEB_DIR / "index.html"
                content = html_path.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(content)))
                self.end_headers()
                self.wfile.write(content)
            elif self.path == "/api/state":
                self._send_json(200, session.step_and_snapshot())
            else:
                self._send_json(404, {"error": "Not found"})

        def do_POST(self) -> None:
            if self.path == "/api/config":
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    body = json.loads(raw.decode("utf-8"))
                except json.JSONDecodeError:
                    self._send_json(400, {"error": "Invalid JSON"})
                    return
                updated = session.apply_config(body)
                self._send_json(200, {"config": updated})
            else:
                self._send_json(404, {"error": "Not found"})

    return DashboardHandler


def run_server(host: str = "127.0.0.1", port: int = 8080) -> None:
    """Start the interactive live presentation dashboard server."""
    session = SimulationSession()
    server = ThreadingHTTPServer((host, port), make_handler(session))
    print(f"Vision Line Follower Dashboard running at http://{host}:{port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
