# Teleoperated Arm System - Web Interface

A modern, high-contrast, animated web dashboard for controlling and visualizing a teleoperated robotic arm, inspired by the reference layout and linked with the ESP32 `arm_controller.ino`.

---

## Features
- **Modern High-Contrast Dashboard**: Replicates the reference interface layout in English, with custom branding/logos removed.
- **Animated 2D Vector / SVG Robotic Arm**: Dynamic articulated kinematic arm with rotating base turntable, shoulder pitch, elbow flexion, and gripping claws.
- **Dynamic Leader Lines**: SVG lines that dynamically track and link each joint anchor node directly to its corresponding servo gauge bar.
- **Real-Time Servo Telemetry Gauges**: High-contrast black gauge bars with real-time numeric angle readouts (`90.00°`) and interactive draggable sliders.
- **ESP32 Wi-Fi HTTP Integration**: Direct communication with `arm_controller.ino` via `/info`, `/status`, `/set`, `/kill`, and `/enable`.
- **Demo / Simulation Mode**: Built-in kinematic animation engine allowing full testing, animation, and interaction even when the ESP32 is offline.
- **Placeholder Feature Buttons**: "Save Positions", "Play Movements", "Stop Movement", "Export Positions", "Import Positions", and "Reset Positions" with responsive toast notifications.
- **Modular Robotic Arm Stage**: Center container `#armViewport` is isolated and ready for your future 3D/custom arm model replacement.

---

## How to Run

### Option 1: Direct File Open
Simply double-click `index.html` to open it in Google Chrome, Microsoft Edge, or any modern web browser.

### Option 2: Local Web Server
You can run any lightweight web server:
```bash
# Using Python
python -m http.server 8080

# Then open in browser:
http://localhost:8080
```

---

## Connecting to ESP32
1. Flash `arm_controller.ino` to your ESP32.
2. Ensure your computer and ESP32 are on the same 2.4 GHz Wi-Fi network.
3. Check the ESP32 Serial Monitor (115200 baud) for its IP address (e.g. `192.168.1.50`).
4. Enter the ESP32 IP into the top-left box on the dashboard and click **CONNECT**.
5. Once connected, the dashboard switches to live telemetry:
   - Moving the sliders sends target angles to the servos.
   - Live angles reflect actual servo positions.
   - Clicking **DETENER MOVIMIENTO** or **STOP** triggers an emergency stop (`/kill`).
