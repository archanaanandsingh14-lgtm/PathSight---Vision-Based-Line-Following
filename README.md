# Project 10: Vision-Based Line Following Robot

**Author:** Archana Singh  
**Track:** 10 — Vision-Based Line Following  
**Stack:** Python 3.9+, OpenCV, NumPy, Differential-Drive PID Control, Arduino/ESP32 UART Firmware, Interactive Web Simulator

---

## Overview

Traditional line-following robots rely on downward-facing IR sensor arrays that only sample a few centimeters ahead of the chassis, making them blind to upcoming sharp curves and sensitive to uneven lighting. This project implements a complete **vision-based line following system** using a forward-tilted monocular camera, **Inverse Perspective Mapping (IPM)**, **illumination-resilient hybrid thresholding**, **multi-ROI lookahead tracking**, and a **filtered PID steering controller**—complete with a real-time **closed-loop kinematic simulator**, **interactive web tuning dashboard**, **hardware motor driver firmware**, and **full engineering documentation**.

```mermaid
flowchart LR
    A["Camera / Simulator (640x480 BGR)"] --> B["Perspective Warp (IPM Bird's-Eye)"]
    B --> C["CLAHE + Blur + Adaptive & Otsu Mask"]
    C --> D["Multi-ROI Weighted Centroid & Heading Slope"]
    D --> E["Filtered PID Controller (Kp, Ki, Kd)"]
    E --> F["Differential Drive Mixer + Curve Slowdown"]
    F --> G["UART Serial Bridge (L:pwm,R:pwm)"]
    G --> H["Arduino / ESP32 + L298N Motors"]
```

---

## Key Features

- **Perspective Correction (IPM):** Warps the tilted camera trapezoid into a top-down bird's-eye view (`src/vision.py`) so lateral pixel offsets remain geometrically consistent across near and far distances.
- **Shadow & Lighting Resilience:** Combines Contrast-Limited Adaptive Histogram Equalization (CLAHE), Gaussian smoothing, and the intersection of Gaussian Adaptive + Otsu thresholding with morphological filtering.
- **Multi-ROI Lookahead Estimation:** Evaluates three weighted horizontal bands (`far`, `mid`, `near`) and blends lateral offset with line heading angle so the robot begins steering into turns early.
- **Filtered PID + Anti-Windup:** Discrete PID controller (`src/pid.py`) with integral clamping, low-pass derivative filtering to reject pixel jitter, and dynamic live gain updates.
- **Line-Lost Recovery Memory:** Remembers the last known turn direction (`-1` left / `+1` right) to recover smoothly across dashed/broken line gaps.
- **Interactive Web Presentation Dashboard:** Zero-dependency HTTP server (`src/server.py` + `web/index.html`) displaying live vision HUD, binary mask PiP, top-down track minimap, real-time Cross-Track Error plot, and live PID/lighting sliders.
- **Hardware-Ready Serial Bridge & Firmware:** UART protocol (`L:<left>,R:<right>\n` at `115200` baud) with a 500 ms watchdog failsafe in `firmware/line_follower_motor_driver.ino`.

---

## Quickstart

### 1. Install Dependencies
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

### 2. Launch the Live Presentation & Tuning Dashboard (Recommended for Demo)
```bash
python3 -m src.main --serve --port 8080
```
Open **http://127.0.0.1:8080** in your browser to switch tracks (`circuit`, `oval`, `hairpin`, `dashed`), adjust PID gains live, and stress-test lighting shadows.

### 3. Run the OpenCV Simulator Window or Headless Benchmark
```bash
# Interactive OpenCV window
python3 -m src.main --simulate --track circuit

# Headless benchmark run
python3 -m src.main --simulate --headless --track hairpin --steps 450
```

### 4. Run with Physical Webcam & Arduino/ESP32 Hardware
```bash
python3 -m src.main --source 0 --serial /dev/ttyUSB0 --kp 1.15 --ki 0.04 --kd 0.28
```

### 5. Run Automated Tests
```bash
python3 -m unittest discover -s tests -v
```

---

## Verified Simulation Benchmarks (450 Frames per Track)

Generated via `python3 scripts/generate_docs_assets.py` at `640x480` resolution:

| Track Preset | RMS CTE (px) | Mean CTE (px) | Max CTE (px) | Line Detection | Avg Latency | Throughput |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Oval** (Baseline) | 2.82 | 2.62 | 4.78 | 100.00% | 12.82 ms | 78.0 FPS |
| **Circuit** (S-Curves) | 6.43 | 4.81 | 22.74 | 99.78% | 12.82 ms | 78.0 FPS |
| **Hairpin** (Tight Chicanes) | 12.12 | 7.35 | 60.53 | 100.00% | 12.88 ms | 77.7 FPS |
| **Dashed** (Broken Tape) | 6.15 | 4.42 | 22.16 | 99.78% | 12.81 ms | 78.1 FPS |

![Cross-Track Error Benchmark](docs/images/benchmark_cte.png)

| Vision HUD (Circuit) | Arena Trajectory Minimap (Circuit) |
| :---: | :---: |
| ![Vision HUD](docs/images/circuit_hud.png) | ![Arena Minimap](docs/images/circuit_minimap.png) |

---

## Repository Structure

```text
.
├── README.md
├── pyproject.toml
├── requirements.txt
├── src/
│   ├── __init__.py
│   ├── config.py          # Dataclass configurations (Vision, PID, Motor, Simulator)
│   ├── vision.py          # IPM warp, CLAHE, adaptive+Otsu mask, multi-ROI tracker
│   ├── pid.py             # Filtered PID controller with anti-windup
│   ├── motor.py           # Differential-drive mixer & UART serial bridge
│   ├── simulator.py       # Closed-loop 2D arena + synthetic perspective camera
│   ├── server.py          # Zero-dependency HTTP telemetry & tuning server
│   └── main.py            # Unified CLI entrypoint (--serve, --simulate, --source)
├── web/
│   └── index.html         # Live web presentation & PID tuning dashboard
├── firmware/
│   └── line_follower_motor_driver.ino  # Arduino/ESP32 L298N motor driver + watchdog
├── scripts/
│   └── generate_docs_assets.py         # Reproducible benchmark & plot generator
├── tests/
│   └── test_line_follower.py           # Unit & closed-loop integration test suite
└── docs/
    ├── TECHNICAL_DOCUMENTATION.md      # Full engineering report & math
    ├── PROGRESS_LOG.md                 # Milestone progress documentation
    ├── PRESENTATION_SLIDES.md          # Presentation deck & live demo script
    └── images/                         # Generated HUD, minimap, and CTE charts
```

---

## Documentation Links
- [Technical Documentation](docs/TECHNICAL_DOCUMENTATION.md)
- [Progress Log](docs/PROGRESS_LOG.md)
- [Presentation Slides & Demo Guide](docs/PRESENTATION_SLIDES.md)
