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

### 4. Plug-and-Play Hardware Integration (Webcam + Arduino/ESP32)
```bash
# 1. Run environment, serial port, and pipeline self-check
python3 -m src.main --doctor

# 2. Auto-detect Arduino USB serial port & launch with camera 0
python3 -m src.main --source 0 --serial auto

# 3. Save calibrated parameters once and reuse plug-and-play
python3 -m src.main --kp 1.35 --ki 0.03 --kd 0.32 --serial auto --save-config bot.json
python3 -m src.main --source 0 --config bot.json
```
See the printable **[Hardware Integration Manual (PDF)](docs/Hardware_Integration_Manual.pdf)** for Arduino/L298N pinouts, power wiring, serial protocol, and calibration steps.

### 5. Run Automated Tests & 48-Run Stress Benchmark
```bash
python3 -m unittest discover -s tests -v
python3 scripts/stress_benchmark.py
```

---

## Verified Simulation Benchmarks (750-Step Full Laps + 48 Stress Runs)

### Baseline Full-Lap Benchmarks (750 Frames per Track, `640x480`)

| Track Preset | RMS CTE (px) | Mean CTE (px) | Max CTE (px) | Line Detection | Avg Latency | Throughput |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Oval** (Baseline) | 1.79 | 1.68 | 3.20 | 100.00% | 16.94 ms | 59.0 FPS |
| **Circuit** (S-Curves) | 3.07 | 2.48 | 11.62 | 100.00% | 17.10 ms | 58.5 FPS |
| **Hairpin** (Tight Corners) | 4.71 | 3.52 | 15.44 | 99.33% | 17.09 ms | 58.5 FPS |
| **Dashed** (Broken Tape) | 2.88 | 2.34 | 11.71 | 100.00% | 17.09 ms | 58.5 FPS |

### Randomized Stress Suite (12 Runs per Track = 48 Runs)
Each track was tested across 12 randomized combinations of initial lateral/heading offsets, speeds (`125–179 PWM`), shadow gradients (`0.0–0.45`), and sensor noise (`2–12 std`):

| Track Preset | Runs | Avg RMS CTE | Worst Max CTE | Min Detection | Min Track Sector Coverage |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Oval** | 12 | 2.09 px | 10.54 px | 100.00% | 100.0% |
| **Circuit** | 12 | 3.19 px | 21.37 px | 100.00% | 100.0% |
| **Hairpin** | 12 | 4.44 px | 39.12 px | 99.12% | 100.0% |
| **Dashed** | 12 | 3.06 px | 21.30 px | 100.00% | 100.0% |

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
- [Hardware Integration Manual (PDF)](docs/Hardware_Integration_Manual.pdf)
- [Technical Documentation](docs/TECHNICAL_DOCUMENTATION.md)
- [Progress Log](docs/PROGRESS_LOG.md)
- [Presentation Slides & Demo Guide](docs/PRESENTATION_SLIDES.md)
