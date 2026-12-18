# Progress Documentation — Project 10: Vision-Based Line Following

**Contributor:** Archana Singh  
**Project Track:** 10. Vision-Based Line Following  
**Target Review:** Friday, 18 December 2026

---

## Milestone Log

### Phase 1 — Requirements & System Architecture
- **Objective:** Replace brittle single-row IR sensor arrays with a monocular camera + computer vision pipeline capable of lookahead curve anticipation and illumination-resilient line tracking.
- **Decisions Made:**
  - Chose Python + OpenCV (`cv2`, `numpy`) for rapid real-time frame processing (~80 FPS at `640x480`).
  - Selected Inverse Perspective Mapping (IPM) + Multi-ROI weighted centroid tracking instead of single-scanline thresholding so the controller anticipates curves before the chassis overshoots.
  - Defined a clean UART protocol (`L:<left_pwm>,R:<right_pwm>\n` at `115200` baud) with a 500 ms Arduino/ESP32 watchdog failsafe.

### Phase 2 — Vision Pipeline Implementation (`src/vision.py`)
- Implemented `LineVisionProcessor`:
  - Optional trapezoid-to-bird's-eye perspective warp (`cv2.getPerspectiveTransform` / `cv2.warpPerspective`).
  - Lighting normalization using CLAHE (`clipLimit=2.2`, `8x8` tiles) + Gaussian blur.
  - Hybrid segmentation combining `cv2.adaptiveThreshold` (Gaussian) and Otsu global thresholding (`THRESH_BINARY_INV` / `THRESH_BINARY`) with morphological opening/closing to suppress floor noise while preserving line continuity under shadows.
  - Multi-band ROI tracker across 3 weighted horizontal bands (`0.45–0.62`, `0.62–0.80`, `0.80–0.96`) computing both lateral offset and lookahead heading slope.
  - Added directional line-lost recovery memory (`recovery_direction`) for dashed tracks and extreme corner exits.

### Phase 3 — PID Control & Differential Drive Mixing (`src/pid.py`, `src/motor.py`)
- Implemented `PIDController` with:
  - Integral anti-windup clamping (`integral_limit=0.5`).
  - Exponential low-pass derivative filtering (`derivative_alpha=0.35`) to prevent high-frequency pixel jitter from amplifying motor chatter.
  - Dynamic gain updates (`update_gains`) for live dashboard tuning.
- Implemented `DifferentialDriveMixer` with smooth curve-speed reduction (`slowdown_on_curve=0.30`) and spin-in-place search recovery when the line is temporarily lost.

### Phase 4 — Closed-Loop Kinematic Simulator & Live Web Dashboard (`src/simulator.py`, `src/server.py`, `web/index.html`)
- Built a 2D world (`1200x900`) differential-drive simulator projecting a tilted perspective camera view with configurable lighting gradients and sensor noise across 4 track presets: `oval`, `circuit`, `hairpin`, and `dashed`.
- Built a zero-dependency HTTP presentation & tuning dashboard (`python3 -m src.main --serve`) displaying live HUD video, binary mask PiP, arena minimap, real-time Cross-Track Error chart, and interactive PID/track sliders.

### Phase 5 — Embedded Firmware, Testing & Documentation
- Added `firmware/line_follower_motor_driver.ino` for Arduino/ESP32 + L298N H-bridge motor control with watchdog safety cutoff.
- Added automated unit + closed-loop integration tests (`tests/test_line_follower.py`) and benchmark plot generation (`scripts/generate_docs_assets.py`).
- Completed technical documentation, presentation slide guide, and GitHub-ready repository structure.
