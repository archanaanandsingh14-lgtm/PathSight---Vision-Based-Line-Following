# Presentation Deck — Project 10: Vision-Based Line Following

**Presenter:** Archana Singh  
**Date:** Friday, 18 December 2026

---

## Slide 1 — Title & Problem Statement
- **Title:** Project 10: Vision-Based Line Following Robot
- **Why Vision instead of IR Sensors?**
  - Traditional IR arrays only see ~2–3 cm directly under the chassis (zero lookahead).
  - Struggle with uneven indoor lighting, shadows, dashed gaps, and sharp chicanes.
  - A camera sees **ahead** of the robot, enabling **curve anticipation**, **heading estimation**, and **adaptive thresholding**.

---

## Slide 2 — System Architecture (End-to-End Pipeline)
1. **Capture / Simulator:** `640x480` BGR camera feed (webcam, video, or closed-loop kinematic simulator).
2. **Perspective Warp (IPM):** Transforms tilted forward view into a bird's-eye top-down plane.
3. **Illumination-Resilient Segmentation:** CLAHE + Gaussian Blur + Hybrid Adaptive & Otsu Threshold + Morphology.
4. **Multi-ROI Lookahead Tracker:** 3 horizontal bands (Far `25%`, Mid `35%`, Near `40%`) compute lateral offset + heading angle.
5. **Filtered PID Controller:** Computes bounded steering command with anti-windup and derivative smoothing.
6. **Differential Drive & Hardware Bridge:** Converts steering into `(left_pwm, right_pwm)` sent via USB-UART (`115200` baud) to Arduino/L298N firmware.

---

## Slide 3 — Key Engineering Innovations
- **Hybrid Adaptive + Otsu Masking:** Adaptive Gaussian thresholding handles shadows/glare gradients, while intersecting with Otsu prevents background noise when no line is in view.
- **Lookahead Heading Blending:** Combines lateral error (`75%`) with far-to-near line slope (`25%`) so the robot starts turning *before* hitting the apex.
- **Curve Speed Regulation:** Automatically reduces forward PWM up to 30% on sharp turns (`slowdown_on_curve`) to maintain tracking accuracy.
- **Line-Lost Recovery Memory:** Stores last known line direction (`-1` or `+1`) to execute controlled search recovery across broken/dashed lines.

---

## Slide 4 — Live Demo Walkthrough (During Presentation)
Run in terminal:
```bash
python3 -m src.main --serve
```
Open `http://127.0.0.1:8080` in browser and demonstrate:
1. **Baseline Oval & GP S-Curve Circuit:** Show Multi-ROI centroids, binary mask PiP, and low Cross-Track Error.
2. **Shadow Stress Test:** Increase the *Shadow / Lighting Gradient* slider live to `0.50` and show the line remains locked cleanly.
3. **Dashed / Broken Line Recovery:** Switch track to *Dashed / Broken Line* to show seamless bridging across gaps.
4. **Live PID Tuning:** Adjust `Kp` and `Kd` sliders and observe real-time damping response on the Cross-Track Error chart.

---

## Slide 5 — Hardware Deployment & Future Scope
- **Hardware Ready:** Plug in webcam (`--source 0`) and Arduino/ESP32 running `firmware/line_follower_motor_driver.ino` (`--serial /dev/ttyUSB0`).
- **Safety:** Firmware implements a 500 ms serial watchdog to stop motors immediately if communication drops.
- **Future Enhancements:**
  - Junction / T-intersection classification using contour branching.
  - ArUco / AprilTag marker speed zones.
  - Edge deployment on Raspberry Pi 5 / Jetson Nano with camera calibration intrinsics.
