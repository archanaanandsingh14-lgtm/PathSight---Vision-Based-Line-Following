"""Unit and closed-loop integration tests for Vision-Based Line Following."""

import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from src import AppConfig, VisionLineFollower
from src.config import MotorConfig, PIDConfig, SimulatorConfig, VisionConfig
from src.main import run_simulation_benchmark
from src.motor import DifferentialDriveMixer, SerialMotorBridge, auto_detect_serial_port
from src.pid import PIDController
from src.server import SimulationSession
from src.simulator import TrackSimulator
from src.vision import LineVisionProcessor


def make_synthetic_line_image(
    width: int = 640,
    height: int = 480,
    line_x_top: int = 320,
    line_x_bot: int = 320,
    dark_line: bool = True,
) -> np.ndarray:
    """Create a synthetic camera frame containing a straight or tilted line."""
    bg = 235 if dark_line else 25
    fg = 20 if dark_line else 240
    img = np.full((height, width, 3), bg, dtype=np.uint8)
    cv2.line(img, (line_x_top, 0), (line_x_bot, height), (fg, fg, fg), 26)
    return img


class TestPIDController(unittest.TestCase):
    def test_proportional_and_clamping(self) -> None:
        pid = PIDController(PIDConfig(kp=2.0, ki=0.0, kd=0.0, output_limit=1.0))
        self.assertAlmostEqual(pid.compute(0.25), 0.5)
        self.assertAlmostEqual(pid.compute(0.9), 1.0)
        self.assertAlmostEqual(pid.compute(-0.9), -1.0)

    def test_integral_anti_windup_and_reset(self) -> None:
        pid = PIDController(
            PIDConfig(kp=0.0, ki=1.0, kd=0.0, integral_limit=0.4, output_limit=1.0)
        )
        for _ in range(10):
            out = pid.compute(0.5, dt=1.0)
        self.assertAlmostEqual(out, 0.4)
        pid.reset()
        self.assertAlmostEqual(pid.compute(0.0, dt=1.0), 0.0)


class TestLineVisionProcessor(unittest.TestCase):
    def test_centered_left_and_right_line_detection(self) -> None:
        proc = LineVisionProcessor(VisionConfig(use_perspective_warp=False))

        center_res = proc.process(make_synthetic_line_image(line_x_top=320, line_x_bot=320))
        self.assertTrue(center_res.line_detected)
        self.assertLess(abs(center_res.lateral_error), 0.05)

        left_res = proc.process(make_synthetic_line_image(line_x_top=160, line_x_bot=160))
        self.assertTrue(left_res.line_detected)
        self.assertLess(left_res.lateral_error, -0.3)

        right_res = proc.process(make_synthetic_line_image(line_x_top=480, line_x_bot=480))
        self.assertTrue(right_res.line_detected)
        self.assertGreater(right_res.lateral_error, 0.3)

    def test_light_polarity_and_line_lost_memory(self) -> None:
        proc = LineVisionProcessor(
            VisionConfig(line_polarity="light", use_perspective_warp=False)
        )
        res = proc.process(
            make_synthetic_line_image(line_x_top=470, line_x_bot=470, dark_line=False)
        )
        self.assertTrue(res.line_detected)
        self.assertGreater(res.combined_error, 0.2)

        blank = np.full((480, 640, 3), 25, dtype=np.uint8)
        lost_res = proc.process(blank)
        self.assertFalse(lost_res.line_detected)
        self.assertEqual(lost_res.recovery_direction, 1)


class TestMotorAndSerial(unittest.TestCase):
    def test_differential_mixing_and_search_mode(self) -> None:
        mixer = DifferentialDriveMixer(
            MotorConfig(base_speed=150, turn_gain=120.0, search_pwm=100)
        )
        straight = mixer.mix(0.0, line_detected=True, recovery_direction=1)
        self.assertEqual(straight.left_pwm, 150)
        self.assertEqual(straight.right_pwm, 150)

        turn_right = mixer.mix(0.5, line_detected=True, recovery_direction=1)
        self.assertGreater(turn_right.left_pwm, turn_right.right_pwm)

        search_left = mixer.mix(0.0, line_detected=False, recovery_direction=-1)
        self.assertEqual(search_left.left_pwm, -100)
        self.assertEqual(search_left.right_pwm, 100)
        self.assertEqual(search_left.mode, "search")

    def test_serial_dry_run_payload(self) -> None:
        bridge = SerialMotorBridge(port="")
        self.assertFalse(bridge.connected)
        mixer = DifferentialDriveMixer()
        payload = bridge.send(mixer.mix(0.0, True, 1))
        self.assertTrue(payload.startswith("L:"))
        self.assertIn(",R:", payload)


class TestClosedLoopSimulationAndDashboard(unittest.TestCase):
    def test_oval_and_circuit_tracking_accuracy(self) -> None:
        oval_metrics = run_simulation_benchmark(track="oval", steps=250, headless=True)
        self.assertLess(oval_metrics["rms_cte_px"], 6.0)
        self.assertGreaterEqual(oval_metrics["detection_rate_pct"], 98.0)

        circuit_metrics = run_simulation_benchmark(
            track="circuit", steps=300, headless=True
        )
        self.assertLess(circuit_metrics["rms_cte_px"], 8.0)
        self.assertGreaterEqual(circuit_metrics["detection_rate_pct"], 97.0)

    def test_hairpin_full_lap_no_shortcuts(self) -> None:
        sim = TrackSimulator(SimulatorConfig(track_name="hairpin"))
        wps = np.array(sim.waypoints, dtype=np.float32)
        visited_sectors = set()
        with VisionLineFollower(AppConfig()) as follower:
            for _ in range(750):
                frame = sim.render_camera_frame(640, 480)
                out = follower.step(frame)
                sim.step_kinematics(out.motor.left_pwm, out.motor.right_pwm)
                idx = int(
                    np.argmin(
                        (wps[:, 0] - sim.pose.x) ** 2 + (wps[:, 1] - sim.pose.y) ** 2
                    )
                )
                visited_sectors.add((idx * 16) // len(wps))
        self.assertEqual(len(visited_sectors), 16)

    def test_plug_and_play_config_roundtrip_and_auto_serial(self) -> None:
        cfg = AppConfig()
        cfg.pid.kp = 1.42
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "bot.json"
            cfg.save_json(p)
            loaded = AppConfig.load_json(p)
        self.assertAlmostEqual(loaded.pid.kp, 1.42)
        self.assertIsInstance(auto_detect_serial_port(), str)
        bridge = SerialMotorBridge(port="auto")
        self.assertIsNotNone(bridge.send(DifferentialDriveMixer().mix(0.0, True, 1)))

    def test_dashboard_session_lifecycle(self) -> None:
        session = SimulationSession()
        cfg = session.apply_config({"track": "hairpin", "kp": 1.3, "base_speed": 140})
        self.assertEqual(cfg["track"], "hairpin")
        self.assertAlmostEqual(cfg["kp"], 1.3)
        snap = session.step_and_snapshot()
        self.assertIn("hud_jpeg", snap)
        self.assertIn("map_jpeg", snap)
        self.assertIn("metrics", snap)


if __name__ == "__main__":
    unittest.main()
