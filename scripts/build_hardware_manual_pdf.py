"""Generate the Hardware Integration Manual PDF for Arduino + L298N + Camera bot."""

import subprocess
import tempfile
from pathlib import Path

CHROME_BIN = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"

HTML_CONTENT = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<title>Hardware Integration Manual — Project 10: Vision-Based Line Following</title>
<style>
  @page {
    size: A4;
    margin: 16mm 15mm 18mm 15mm;
    @bottom-right {
      content: "Page " counter(page) " of " counter(pages);
      font-size: 9px;
      color: #64748b;
    }
  }
  * { box-sizing: border-box; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    color: #0f172a;
    font-size: 11px;
    line-height: 1.5;
    margin: 0;
  }
  .cover {
    background: linear-gradient(135deg, #0f172a 0%, #1e293b 100%);
    color: #f8fafc;
    padding: 24px 26px;
    border-radius: 10px;
    margin-bottom: 18px;
  }
  .cover .tag {
    display: inline-block;
    background: #0284c7;
    color: #fff;
    font-size: 9.5px;
    font-weight: 700;
    letter-spacing: 0.8px;
    text-transform: uppercase;
    padding: 3px 9px;
    border-radius: 4px;
    margin-bottom: 8px;
  }
  .cover h1 { margin: 0 0 6px 0; font-size: 22px; letter-spacing: -0.2px; }
  .cover p { margin: 0; color: #cbd5e1; font-size: 11.5px; }
  .meta-grid {
    display: grid;
    grid-template-columns: repeat(4, 1fr);
    gap: 10px;
    margin-top: 14px;
    padding-top: 12px;
    border-top: 1px solid #334155;
    font-size: 10px;
  }
  .meta-grid strong { display: block; color: #38bdf8; font-size: 10.5px; }

  h2 {
    font-size: 14.5px;
    color: #0f172a;
    border-bottom: 2px solid #0284c7;
    padding-bottom: 4px;
    margin: 18px 0 8px 0;
    page-break-after: avoid;
  }
  h3 {
    font-size: 12px;
    color: #1e293b;
    margin: 12px 0 5px 0;
    page-break-after: avoid;
  }
  p, ul, ol { margin: 5px 0 8px 0; }
  ul, ol { padding-left: 18px; }
  li { margin-bottom: 3px; }

  table {
    width: 100%;
    border-collapse: collapse;
    margin: 8px 0 12px 0;
    font-size: 10.5px;
    page-break-inside: avoid;
  }
  th, td {
    border: 1px solid #cbd5e1;
    padding: 6px 8px;
    text-align: left;
  }
  th {
    background: #f1f5f9;
    font-weight: 700;
    color: #0f172a;
  }
  tr:nth-child(even) td { background: #f8fafc; }

  code {
    font-family: "SFMono-Regular", Menlo, Consolas, monospace;
    background: #f1f5f9;
    padding: 1px 4px;
    border-radius: 3px;
    font-size: 10px;
    color: #0f172a;
  }
  pre {
    background: #0f172a;
    color: #e2e8f0;
    padding: 10px 12px;
    border-radius: 6px;
    font-family: "SFMono-Regular", Menlo, Consolas, monospace;
    font-size: 9.8px;
    line-height: 1.45;
    overflow-x: auto;
    margin: 6px 0 10px 0;
    page-break-inside: avoid;
  }
  .callout {
    border-left: 4px solid #0284c7;
    background: #f0f9ff;
    padding: 9px 12px;
    border-radius: 0 6px 6px 0;
    margin: 8px 0 12px 0;
    page-break-inside: avoid;
  }
  .callout.warn {
    border-left-color: #d97706;
    background: #fffbeb;
  }
  .callout strong { display: block; margin-bottom: 2px; }
  .diagram-box {
    border: 1px solid #cbd5e1;
    border-radius: 8px;
    padding: 10px;
    background: #ffffff;
    margin: 8px 0 12px 0;
    text-align: center;
    page-break-inside: avoid;
  }
  .page-break { page-break-before: always; }
</style>
</head>
<body>

<div class="cover">
  <div class="tag">Robotics Club &bull; Hardware Integration Guide</div>
  <h1>Project 10: Vision-Based Line Following Robot</h1>
  <p>Plug-and-Play Manual for Connecting Camera, Host Compute (Laptop / Raspberry Pi), Arduino Motor Controller, and L298N Dual H-Bridge</p>
  <div class="meta-grid">
    <div><strong>Software Author</strong>Archana Singh</div>
    <div><strong>Serial Protocol</strong>115200 Baud UART</div>
    <div><strong>Frame Format</strong><code>L:&lt;pwm&gt;,R:&lt;pwm&gt;\n</code></div>
    <div><strong>Safety Watchdog</strong>500 ms Auto-Stop</div>
  </div>
</div>

<h2>1. System Architecture &amp; Team Division</h2>
<p>The software stack runs on the host computer (laptop or Raspberry Pi) and acts as a <strong>plug-and-play vision-to-motor controller</strong>. Your Arduino hardware does <strong>zero image processing</strong>—it only receives signed wheel PWM commands over USB serial and drives the L298N H-bridge safely.</p>

<div class="diagram-box">
  <svg width="100%" height="125" viewBox="0 0 680 125" xmlns="http://www.w3.org/2000/svg">
    <defs>
      <marker id="arrow" markerWidth="8" markerHeight="8" refX="6" refY="3" orient="auto">
        <path d="M0,0 L0,6 L7,3 z" fill="#0284c7" />
      </marker>
    </defs>
    <!-- Boxes -->
    <rect x="8" y="25" width="135" height="68" rx="8" fill="#f0f9ff" stroke="#0284c7" stroke-width="1.5"/>
    <text x="75" y="48" text-anchor="middle" font-size="11" font-weight="bold" fill="#0f172a">USB / CSI Camera</text>
    <text x="75" y="64" text-anchor="middle" font-size="9.5" fill="#475569">640x480 @ 30+ FPS</text>
    <text x="75" y="79" text-anchor="middle" font-size="9.5" fill="#475569">Tilted 25°–40° Down</text>

    <rect x="178" y="18" width="165" height="82" rx="8" fill="#0f172a" stroke="#0284c7" stroke-width="1.5"/>
    <text x="260" y="41" text-anchor="middle" font-size="11" font-weight="bold" fill="#38bdf8">Python Vision Software</text>
    <text x="260" y="57" text-anchor="middle" font-size="9.5" fill="#e2e8f0">IPM Warp + Adaptive Mask</text>
    <text x="260" y="72" text-anchor="middle" font-size="9.5" fill="#e2e8f0">Multi-ROI + Filtered PID</text>
    <text x="260" y="87" text-anchor="middle" font-size="9.5" fill="#94a3b8">python3 -m src.main</text>

    <rect x="378" y="25" width="135" height="68" rx="8" fill="#fef3c7" stroke="#d97706" stroke-width="1.5"/>
    <text x="445" y="48" text-anchor="middle" font-size="11" font-weight="bold" fill="#0f172a">Arduino / ESP32</text>
    <text x="445" y="64" text-anchor="middle" font-size="9.5" fill="#475569">115200 Baud USB-UART</text>
    <text x="445" y="79" text-anchor="middle" font-size="9.5" fill="#475569">500 ms Watchdog</text>

    <rect x="548" y="25" width="124" height="68" rx="8" fill="#ecfdf5" stroke="#059669" stroke-width="1.5"/>
    <text x="610" y="48" text-anchor="middle" font-size="11" font-weight="bold" fill="#0f172a">L298N + Motors</text>
    <text x="610" y="64" text-anchor="middle" font-size="9.5" fill="#475569">PWM [-255 .. +255]</text>
    <text x="610" y="79" text-anchor="middle" font-size="9.5" fill="#475569">7.4V–12V Battery</text>

    <!-- Arrows -->
    <line x1="143" y1="59" x2="174" y2="59" stroke="#0284c7" stroke-width="2" marker-end="url(#arrow)"/>
    <line x1="343" y1="59" x2="374" y2="59" stroke="#0284c7" stroke-width="2" marker-end="url(#arrow)"/>
    <line x1="513" y1="59" x2="544" y2="59" stroke="#0284c7" stroke-width="2" marker-end="url(#arrow)"/>
  </svg>
</div>

<h2>2. Bill of Materials (Hardware Checklist)</h2>
<table>
  <thead>
    <tr><th>Component</th><th>Recommended Spec</th><th>Notes</th></tr>
  </thead>
  <tbody>
    <tr><td>Microcontroller</td><td>Arduino Uno / Nano / ESP32</td><td>Flash <code>firmware/line_follower_motor_driver.ino</code></td></tr>
    <tr><td>Motor Driver</td><td>L298N or TB6612FNG Dual H-Bridge</td><td>Must support separate PWM + 2 direction pins per channel</td></tr>
    <tr><td>Chassis &amp; Motors</td><td>2WD or 4WD Differential Drive (200–300 RPM BO/N20)</td><td>Matched left/right gearboxes</td></tr>
    <tr><td>Camera</td><td>USB Webcam (Logitech C270 / generic UVC) or RPi Camera</td><td>Mounted 12–20 cm high, tilted 25°–40° downward</td></tr>
    <tr><td>Power Supply</td><td>2S/3S LiPo (7.4V–11.1V) + 5V UBEC/Powerbank</td><td><strong>Share GND</strong> between battery, L298N, and Arduino</td></tr>
  </tbody>
</table>

<div class="page-break"></div>

<h2>3. Exact Pin Mapping (Arduino Uno / Nano &harr; L298N)</h2>
<p>The provided firmware (<code>firmware/line_follower_motor_driver.ino</code>) expects the exact pin assignments below. Remove the <code>ENA</code> and <code>ENB</code> plastic jumpers on the L298N board before connecting PWM wires.</p>

<table>
  <thead>
    <tr><th>L298N Terminal</th><th>Arduino Pin</th><th>Signal Type</th><th>Function</th></tr>
  </thead>
  <tbody>
    <tr><td><code>ENA</code></td><td><code>D5</code></td><td>PWM (~980 Hz)</td><td>Left motor speed magnitude (0–255)</td></tr>
    <tr><td><code>IN1</code></td><td><code>D6</code></td><td>Digital Output</td><td>Left motor forward polarity</td></tr>
    <tr><td><code>IN2</code></td><td><code>D7</code></td><td>Digital Output</td><td>Left motor reverse polarity</td></tr>
    <tr><td><code>IN3</code></td><td><code>D8</code></td><td>Digital Output</td><td>Right motor forward polarity</td></tr>
    <tr><td><code>IN4</code></td><td><code>D9</code></td><td>Digital Output</td><td>Right motor reverse polarity</td></tr>
    <tr><td><code>ENB</code></td><td><code>D10</code></td><td>PWM (~490 Hz)</td><td>Right motor speed magnitude (0–255)</td></tr>
    <tr><td><code>GND</code></td><td><code>GND</code></td><td>Common Ground</td><td><strong>Mandatory:</strong> tie Battery GND, L298N GND, and Arduino GND together</td></tr>
  </tbody>
</table>

<div class="callout warn">
  <strong>Important Power &amp; Polarity Check</strong>
  Never power DC motors from the Arduino 5V pin. Feed 7.4V–12V into the L298N <code>+12V</code> screw terminal. If a wheel spins backward when given a positive PWM command, simply swap its two motor wires on the L298N output terminal block (<code>OUT1/OUT2</code> or <code>OUT3/OUT4</code>).
</div>

<h2>4. Serial Communication Protocol Specification</h2>
<p>The Python vision host transmits ASCII newline-terminated packets at <strong>115200 baud, 8N1</strong>:</p>
<pre>L:&lt;left_pwm&gt;,R:&lt;right_pwm&gt;\n</pre>
<ul>
  <li><strong>Range:</strong> Signed integers in <code>[-255, +255]</code>. Positive values drive forward; negative values drive reverse (used for sharp pivot turns and line-lost search recovery).</li>
  <li><strong>Example packets:</strong>
    <ul>
      <li><code>L:155,R:155\n</code> &rarr; Straight ahead at base speed</li>
      <li><code>L:205,R:85\n</code> &rarr; Curve right</li>
      <li><code>L:-115,R:115\n</code> &rarr; Line-lost spin-in-place left search</li>
      <li><code>L:0,R:0\n</code> &rarr; Immediate stop</li>
    </ul>
  </li>
  <li><strong>500 ms Watchdog Failsafe:</strong> If the Arduino receives no valid packet for <code>500 ms</code> (e.g., USB cable unplugged or script stopped), <code>stopMotors()</code> automatically sets both channels to <code>0</code>.</li>
</ul>

<h2>5. Plug-and-Play Setup &amp; Integration Steps</h2>
<ol>
  <li><strong>Flash the Firmware:</strong> Open <code>firmware/line_follower_motor_driver.ino</code> in Arduino IDE, select your board &amp; port, and click <strong>Upload</strong>.</li>
  <li><strong>Install Python Dependencies on Host:</strong>
<pre>pip install -r requirements.txt
pip install pyserial</pre>
  </li>
  <li><strong>Run System &amp; Hardware Self-Check (<code>--doctor</code>):</strong>
<pre>python3 -m src.main --doctor</pre>
    This automatically verifies OpenCV, NumPy, <code>pyserial</code>, connected USB serial ports, and available cameras.
  </li>
  <li><strong>Verify Motor Direction Safely (Wheels Elevated!):</strong>
    Use Arduino Serial Monitor at <code>115200</code> baud and send <code>L:120,R:120</code>. Both wheels must spin forward. Send <code>L:0,R:0</code> to stop.</li>
  <li><strong>Launch Plug-and-Play Vision Control:</strong>
<pre># Auto-detect USB Arduino port and use camera 0
python3 -m src.main --source 0 --serial auto

# Or specify port explicitly (Linux: /dev/ttyUSB0, macOS: /dev/cu.usbserial-110)
python3 -m src.main --source 0 --serial /dev/ttyUSB0</pre>
  </li>
</ol>

<h2>6. Camera Mounting &amp; Track Calibration Guide</h2>
<table>
  <thead>
    <tr><th>Parameter / Scenario</th><th>Recommended Setup / CLI Flag</th></tr>
  </thead>
  <tbody>
    <tr><td>Camera Mount Geometry</td><td>Height <code>12–20 cm</code> above floor, pitched down <code>25°–40°</code> so 20–45 cm of track is visible ahead</td></tr>
    <tr><td>Black Tape on White Floor</td><td>Default (<code>--polarity dark</code>)</td></tr>
    <tr><td>White Tape on Dark Floor</td><td>Pass <code>--polarity light</code></td></tr>
    <tr><td>Camera Mounted Vertically Overhead</td><td>Pass <code>--no-warp</code> to bypass trapezoid perspective correction</td></tr>
    <tr><td>Robot Oscillates on Straights</td><td>Lower <code>Kp</code> and raise <code>Kd</code>, e.g. <code>--kp 0.95 --kd 0.38</code></td></tr>
    <tr><td>Robot Understeers on Tight Corners</td><td>Lower speed or raise turn gain via saved JSON config: <code>--save-config bot.json</code></td></tr>
  </tbody>
</table>

<h2>7. Pre-Demo Hardware Troubleshooting</h2>
<table>
  <thead>
    <tr><th>Symptom</th><th>Root Cause</th><th>Quick Fix</th></tr>
  </thead>
  <tbody>
    <tr><td>Serial port detected but motors don't spin</td><td>L298N <code>ENA/ENB</code> jumpers left on, or missing common GND</td><td>Remove jumpers; connect Arduino <code>GND</code> to L298N <code>GND</code></td></tr>
    <tr><td>Arduino resets when motors start</td><td>Voltage sag from shared battery/USB</td><td>Separate motor battery from logic power; add 470 µF capacitor across L298N +12V/GND</td></tr>
    <tr><td>Robot turns opposite to the line</td><td>Left/right motor channels swapped or wire polarity inverted</td><td>Swap <code>L/R</code> motor pairs or reverse <code>OUT1/OUT2</code> wires</td></tr>
    <tr><td>Motors stop after 0.5 seconds</td><td>Watchdog triggered (no serial frames or wrong baud rate)</td><td>Ensure host sends at <code>115200</code> baud and camera FPS &ge; 5 FPS</td></tr>
    <tr><td>False line detection from floor glare</td><td>Specular reflection saturating camera auto-exposure</td><td>Angle camera steeper downward or add matte diffuser / adjust <code>--kp</code></td></tr>
  </tbody>
</table>

</body>
</html>
"""


def main() -> None:
    out_pdf = Path(__file__).resolve().parent.parent / "docs" / "Hardware_Integration_Manual.pdf"
    out_pdf.parent.mkdir(parents=True, exist_ok=True)

    with tempfile.NamedTemporaryFile("w", suffix=".html", delete=False, encoding="utf-8") as tmp:
        tmp.write(HTML_CONTENT)
        tmp_html = Path(tmp.name)

    try:
        cmd = [
            CHROME_BIN,
            "--headless=new",
            "--disable-gpu",
            "--no-pdf-header-footer",
            f"--print-to-pdf={out_pdf}",
            tmp_html.as_uri(),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=True)
        print(f"Generated PDF: {out_pdf} ({out_pdf.stat().st_size} bytes)")
        if res.stderr.strip():
            print(res.stderr.strip())
    finally:
        tmp_html.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
