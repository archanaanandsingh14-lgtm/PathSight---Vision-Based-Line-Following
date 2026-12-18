# Technical Documentation — Vision-Based Line Following Robot

**Project ID:** 10 — Vision-Based Line Following  
**Author:** Archana Singh  
**Version:** 1.0.0  

---

## 1. Problem Statement & Motivation
Line following is a foundational autonomous navigation task in robotics. Conventional hardware designs use 5–8 infrared reflectance sensors mounted beneath the front bumper. This introduces three major limitations:
1. **Zero Lookahead:** The controller only detects deviations once the robot is already leaving the line, causing oscillation at higher speeds.
2. **Lighting Sensitivity:** Ambient sunlight or floor glare easily saturates fixed IR thresholds.
3. **Poor Gap Handling:** Dashed lines or sharp chicanes cause simultaneous loss of all IR channels without directional context.

A monocular camera solves these issues by capturing a rich 2D forward field of view, enabling geometric perspective normalization, adaptive contrast segmentation, lookahead heading estimation, and smooth closed-loop PID steering.

---

## 2. System Architecture

The software pipeline runs as a deterministic per-frame control loop at ~58–59 FPS (`~17 ms` per `640x480` frame on CPU including simulator perspective rendering):

1. **Image Acquisition (`src/main.py` / `src/simulator.py`):** Captures BGR frames from a USB/CSI camera (`cv2.VideoCapture`), video file, or the closed-loop perspective simulator.
2. **Vision Processing (`src/vision.py`):** Warps, normalizes, segments, and extracts multi-band line centroids and heading slope.
3. **PID Steering (`src/pid.py`):** Computes a bounded steering signal $u(t) \in [-1, 1]$.
4. **Differential Drive Mixing (`src/motor.py`):** Converts $(v_{\text{base}}, u(t))$ into left/right motor PWMs $[-255, 255]$.
5. **Embedded Actuation (`firmware/line_follower_motor_driver.ino`):** Parses `L:<left>,R:<right>\n` over `115200` baud UART and drives an L298N/TB6612FNG dual H-bridge with a 500 ms watchdog cutoff.

---

## 3. Computer Vision Pipeline (`src/vision.py`)

### 3.1 Inverse Perspective Mapping (IPM)
A forward-tilted camera introduces perspective foreshortening: parallel track edges appear to converge near the top of the frame. `LineVisionProcessor._ensure_warp_matrix` computes a 4-point homography $M \in \mathbb{R}^{3\times 3}$ via `cv2.getPerspectiveTransform`:
- Source trapezoid: `[(0.16W, 0.35H), (0.84W, 0.35H), (0.98W, 0.98H), (0.02W, 0.98H)]`
- Destination rectangle: `[(0.15W, 0), (0.85W, 0), (0.85W, H), (0.15W, H)]`

### 3.2 Illumination-Resilient Segmentation
To tolerate overhead shadows and uneven floor reflections:
1. Convert BGR to grayscale and apply **CLAHE** (`clipLimit=2.2`, `tileGridSize=(8, 8)`).
2. Apply $5\times 5$ Gaussian blur (`cv2.GaussianBlur`) to suppress sensor noise.
3. Guard against uniform/zero-contrast frames ($\sigma < 6.0$) to avoid false detections when staring at an empty floor.
4. Compute **Gaussian Adaptive Threshold** (`blockSize=121`—wider than the projected track line width so the interior remains solid—and `C=12` for dark lines or `-12` for light lines) and intersect (`bitwise_and`) with **Otsu's global threshold**. This combination suppresses uniform-background noise while preserving tracks that cross shadow boundaries.
5. Apply $5\times 5$ morphological opening followed by closing (`MORPH_OPEN`, `MORPH_CLOSE`) to remove speckles and bridge small tape imperfections.

### 3.3 Near-to-Far Multi-ROI Continuity Tracking & Heading Blending
Instead of a single scanline—or independent band thresholding that could jump across parallel return lanes on sharp hairpins—the warped mask is evaluated from **Near to Far** across three horizontal Regions of Interest (ROIs):

| Band | Vertical Fraction | Weight ($w_i$) | Role |
| :--- | :---: | :---: | :--- |
| Far Lookahead | `0.46 – 0.62` | `0.20` | Anticipates upcoming turns |
| Mid Lookahead | `0.62 – 0.79` | `0.35` | Smooth transition guidance |
| Near Field | `0.79 – 0.96` | `0.45` | Anchor tracking close to nose |

Starting at the Near band (anchored to the previous frame's near centroid `_last_cx`) and stepping upward, each band selects the valid contour (`min_contour_area <= area <= 0.65 * roi_area`) closest to the previous band's centroid within a continuity gate (`<= 0.42 * W`). This ensures the robot stays locked on its current branch all the way around sharp hairpin corners.

- **Normalized Lateral Error:**
  $$e_{\text{lat}} = \text{clip}\left(\frac{\bar{c}_x - W/2}{W/2},\ -1,\ 1\right), \quad \bar{c}_x = \frac{\sum w_i c_{x,i}}{\sum w_i}$$
- **Lookahead Heading Error:** Using the highest and lowest valid band centroids:
  $$e_{\text{hdg}} = \text{clip}\left(\frac{c_{x,\text{far}} - c_{x,\text{near}}}{\max(1,\ c_{y,\text{near}} - c_{y,\text{far}})},\ -1,\ 1\right)$$
- **Combined Control Error:**
  $$e = (1 - \alpha)\,e_{\text{lat}} + \alpha\,e_{\text{hdg}}, \quad \alpha = 0.22$$

When `line_detected` is `False`, the processor emits `recovery_direction` ($\pm 1$ from the last confident offset) so the robot spins toward the missing line until re-acquired.

---

## 4. PID Control & Differential Drive Mixing

### 4.1 Filtered Discrete PID (`src/pid.py`)
$$u_k = K_p e_k + K_i \cdot \text{clip}(I_k, -I_{\max}, I_{\max}) + K_d \tilde{D}_k$$
where the derivative term uses an exponential low-pass filter ($\alpha = 0.35$) to attenuate pixel quantization noise:
$$\tilde{D}_k = \alpha \frac{e_k - e_{k-1}}{\Delta t} + (1 - \alpha)\tilde{D}_{k-1}$$

Default tuned gains: $K_p = 1.35$, $K_i = 0.03$, $K_d = 0.32$.

### 4.2 Differential Drive Mixing (`src/motor.py`)
To maintain cornering stability on tight hairpins, forward PWM scales down smoothly with steering magnitude:
$$v_{\text{fwd}} = v_{\text{base}} \cdot \left(1 - \min(0.75,\ |u| \cdot 0.52)\right)$$
$$\text{PWM}_L = \text{clip}(v_{\text{fwd}} + u \cdot 175,\ -255,\ 255), \quad \text{PWM}_R = \text{clip}(v_{\text{fwd}} - u \cdot 175,\ -255,\ 255)$$

---

## 5. Hardware Wiring & Serial Protocol

### 5.1 Arduino / ESP32 Pin Mapping (`firmware/line_follower_motor_driver.ino`)

| L298N Pin | Arduino Pin | Function |
| :--- | :---: | :--- |
| `ENA` | `D5` (PWM) | Left motor speed |
| `IN1` / `IN2` | `D6` / `D7` | Left motor direction |
| `ENB` | `D10` (PWM) | Right motor speed |
| `IN3` / `IN4` | `D8` / `D9` | Right motor direction |

### 5.2 Wire Protocol & Failsafe
- Baud rate: `115200`
- Command format: `L:<signed_int>,R:<signed_int>\n` (e.g., `L:178,R:112\n`)
- **Watchdog:** If no valid command arrives within `500 ms`, the firmware automatically sets both motors to `0` PWM.

---

## 6. Verification & Benchmark Results

All modules are verified by `tests/test_line_follower.py` and the closed-loop kinematic simulator (`src/simulator.py`) with simulated overhead lighting gradients (`shadow_intensity = 0.22`) and Gaussian sensor noise (`noise_std = 6.0`).

- **Oval Track (750 steps):** `1.79 px` RMS CTE, `3.20 px` max CTE, `100.0%` detection, `59.0 FPS`
- **Circuit Track (750 steps):** `3.07 px` RMS CTE, `11.62 px` max CTE, `100.0%` detection, `58.5 FPS`
- **Hairpin Track (750 steps):** `4.71 px` RMS CTE, `15.44 px` max CTE, `99.33%` detection, `58.5 FPS`
- **Dashed Track (750 steps):** `2.88 px` RMS CTE, `11.71 px` max CTE, `100.0%` detection, `58.5 FPS`
- **48 Randomized Stress Runs (12 per track):** `100.0%` sector coverage across every single run on all 4 maps.

---

## 7. Troubleshooting Guide
- **Robot oscillates on straightaways:** Lower `Kp` (e.g. `0.85`) or increase `Kd` (e.g. `0.35`).
- **Robot loses line on sharp corners:** Lower `base_speed` (`130`) or increase `turn_gain` (`160`).
- **White tape on black mat:** Pass `--polarity light`.
- **Camera mounted directly overhead (no tilt):** Pass `--no-warp` to bypass IPM.
