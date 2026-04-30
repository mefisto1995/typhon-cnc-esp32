# Typhon CNC V1 — ESP32 3-Axis CNC Controller

<div align="center">

![ESP32](https://img.shields.io/badge/ESP32-Firmware_v3.0-blue?style=flat-square&logo=espressif)
![WebSocket](https://img.shields.io/badge/WebSocket-Realtime_UI-green?style=flat-square)
![GCode](https://img.shields.io/badge/G--Code-Compatible-orange?style=flat-square)
![TB6600](https://img.shields.io/badge/TB6600-Stepper_Driver-red?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-lightgrey?style=flat-square)

**Full-featured 3-axis CNC controller running on a single ESP32, with non-blocking stepper control, S-curve acceleration ramps, homing, real-time calibration, and a complete web interface served directly from the microcontroller — no PC software required.**

</div>

---

## Overview

Typhon CNC V1 is a standalone CNC motion controller built entirely on an ESP32. It drives 3 axes (X, Y, Z) via TB6600 stepper drivers, creates its own WiFi access point, and serves a complete HTML/CSS/JS control panel via WebSocket — all from a single `.ino` file with no external server.

The firmware implements non-blocking stepper motion using microsecond-level hardware timers, S-curve acceleration and deceleration ramps, optional limit switch support, real-time calibration tools, and a G-code compatible command set.

---

## System Architecture

```
┌────────────────────────────────────────────────────────────┐
│           Browser (phone / PC / tablet)                    │
│     Control · Calibrate · Test · Config · Pins tabs        │
└───────────────────────┬────────────────────────────────────┘
                        │ WebSocket ws://192.168.4.1:81
                        │ HTTP     http://192.168.4.1
                        ▼
┌────────────────────────────────────────────────────────────┐
│              ESP32 — Typhon CNC V1 v3.0                    │
│         WiFi AP: "Typhon-CNC" / "typhon1234"               │
│                                                            │
│   Non-blocking stepper ISR · S-curve ramps                 │
│   G-code parser · Homing state machine                     │
│   WebSocket broadcast · HTTP REST API                      │
└──────┬─────────────────────┬──────────────────────────────┘
       │ STEP/DIR/EN          │ STEP/DIR/EN (×4 motors)
       ▼                      ▼
┌─────────────┐      ┌──────────────────────────────────────┐
│  TB6600 ×4  │      │  Limit Switches (optional, 6 total)  │
│  Stepper    │      │  X−/X+ · Y−/Y+ · Z−/Z+              │
│  Drivers    │      │  GPIO 34,35,39,36,5,19               │
└──────┬──────┘      └──────────────────────────────────────┘
       ▼
┌─────────────────────────────────────────────────────────────┐
│  NEMA23 Stepper Motors (×4) — X · Y1 · Y2 (ganged) · Z    │
└─────────────────────────────────────────────────────────────┘
```

---

## Key Features

- **Non-blocking stepper control** — microsecond-level pulse timing using `micros()`, never blocks the main loop
- **S-curve acceleration ramps** — configurable ramp distance per axis, smooth velocity transitions
- **4-motor coordinated motion** — X, Y (dual-motor gantry ganged), Z axes
- **G-code compatible** — `G0`, `G1`, `G28`, `G90`, `G91`, `G92`, `M17`, `M18`, `M114`
- **Homing state machine** — approach at fast speed, retract at slow speed, zero position
- **Optional limit switches** — each switch individually enable/disable from UI, no blocking if disconnected
- **Feed rate override** — 10%–200% real-time speed scaling
- **Per-axis velocity sliders** — independent speed control for X, Y, Z
- **Assisted steps/mm calibration** — move a known distance, measure, auto-calculate corrected steps/mm
- **Repeatability test** — move back and forth N times, reports drift in µm
- **Maximum velocity test** — auto-increments speed until limit
- **Continuous jog** — hold button to move, release to stop (mobile-friendly touch events)
- **Command terminal** — with history (arrow keys up/down)
- **Reduced broadcast when idle** — saves CPU and WiFi bandwidth
- **Full pin reference tab** — motor, limit switch, auxiliary pinout table in the web UI

---

## Hardware

| Component | Quantity | Description |
|-----------|----------|-------------|
| ESP32 | 1 | Main controller, WiFi AP |
| TB6600 | 4 | Stepper motor drivers |
| NEMA23 3Nm | 4 | X, Y1, Y2 (gantry), Z motors |
| Limit switches | Up to 6 | Optional, NC recommended |
| LED | 1 | Status indicator (GPIO 4) |
| Reset button | 1 | Hardware reset (GPIO 36) |

### Motor Pin Assignments

| Axis | EN | DIR | STEP | Notes |
|------|----|-----|------|-------|
| X | GPIO 13 | GPIO 16 | GPIO 14 | J1 |
| Y1 | GPIO 27 | GPIO 26 | GPIO 25 | J2 — gantry A |
| Y2 | GPIO 33 | GPIO 32 | GPIO 17 | J3 — gantry B (DIR inverted) |
| Z | GPIO 21 | GPIO 22 | GPIO 23 | J4 — SFU1204 ballscrew |

### Limit Switch Pin Assignments

| Switch | GPIO | Pull-up | Notes |
|--------|------|---------|-------|
| X MIN | 34 | External 10kΩ | Input-only, no internal pull-up |
| X MAX | 35 | External 10kΩ | Input-only |
| Y MIN | 39 | External 10kΩ | Input-only |
| Y MAX | 36 | External 10kΩ | Input-only |
| Z MIN | 5  | Internal | |
| Z MAX | 19 | Internal | |

> GPIOs 34, 35, 36, 39 are input-only on ESP32 and have no internal pull-up resistor. Use a 10kΩ external resistor to 3.3V. NC (normally closed) wiring is recommended.

### TB6600 DIP Switch Settings

| Switches | Function | Setting for Typhon V1 |
|----------|----------|-----------------------|
| SW1–SW3 | Peak current | ~2.5A (NEMA23 3Nm) |
| SW4–SW6 | Microstep | 1/8 → 1600 steps/rev |
| SW7 | Half/Full current stop | ON |

**Default steps/mm:** X = 24.25 · Y = 40.00 · Z = 400.00 (1/8 microstep)

---

## Repository Structure

```
typhon-cnc-esp32/
├── firmware/
│   └── typhon-v3/
│       └── typhon_cnc_v3.ino    # Complete firmware — motion, web UI, G-code, calibration
├── docs/
│   └── images/                  # Hardware and setup photos
├── archive/
│   └── versions/                # Reserved for future versions
├── .gitignore
└── README.md
```

> The entire web interface (HTML/CSS/JS) is embedded as a raw string literal inside `typhon_cnc_v3.ino` via `buildUI()`. No SPIFFS or separate files needed — flash one file and it works.

---

## Getting Started

### Requirements

- Arduino IDE 2.x
- ESP32 board package by Espressif (≥ 2.0)
- Library: **WebSockets by Markus Sattler** (≥ 2.3.x) — install via Library Manager

### Flash

1. Open `firmware/typhon-v3/typhon_cnc_v3.ino`
2. Select board: **ESP32 Dev Module**
3. Flash — no additional uploads needed (UI is embedded)
4. Open Serial Monitor at **115200 baud**
5. Connect to WiFi **`Typhon-CNC`** / **`typhon1234`**
6. Open browser → **`http://192.168.4.1`**

---

## G-Code & Command Reference

### Motion

| Command | Description |
|---------|-------------|
| `G0 X100 Y200 Z10 F1000` | Rapid move, coordinated axes |
| `G1 X50 Y50 F800` | Linear move with feed rate |
| `G90` / `G91` | Absolute / relative mode |
| `G92 X0 Y0 Z0` | Set current position as origin |
| `G28` | Home all axes (requires limit switches) |
| `G28 X` / `G28 Y` / `G28 Z` | Home individual axis |
| `X10` / `Y-20` / `Z5` | Quick jog — single axis |
| `F2000` | Set feed rate (mm/min) |
| `FO75` | Feed override 75% |

### Motors & System

| Command | Description |
|---------|-------------|
| `M17` | Enable motors |
| `M18` / `M84` | Disable motors |
| `STOP` / `M0` | Emergency stop |
| `RESET` | Clear emergency, re-enable motors |
| `M114` / `POS` | Report position (mm and steps) |
| `STATUS` | Full system status |
| `DEMO` | Run demo motion sequence |
| `HELP` | Show all commands |

### Calibration & Testing

| Command | Description |
|---------|-------------|
| `REPET X 20 5` | Repeatability test — X axis, 20mm, 5 reps |
| `VELMAX X` | Maximum velocity test on X axis |
| `TEST LS` | Read all limit switch states |

---

## Web Interface Tabs

| Tab | Features |
|-----|----------|
| **Control** | DRO position display, jog buttons, feed/override sliders, home buttons, terminal |
| **Calibrate** | Assisted steps/mm calibration, per-axis velocity sliders, ramp distance, feed override presets |
| **Tests** | Repeatability test, max velocity test, quick motor tests, live limit switch monitor |
| **Config** | Steps/mm fields, limit switch enable toggles, feed rate default |
| **Pins** | Complete motor, limit switch, and auxiliary pinout reference |

---

## REST API

The firmware exposes a simple HTTP API for integration with external tools:

| Endpoint | Method | Description |
|----------|--------|-------------|
| `/` | GET | Serve the web UI |
| `/api/status` | GET | JSON system status |
| `/api/command` | POST | Send a text command (body = command string) |
| `/api/jog` | POST | Jog an axis `{"axis":"X","dist":10,"feed":1000}` |
| `/api/config` | POST | Update configuration (steps/mm, velocity, limit switches) |
| `/api/home` | POST | Home an axis `axis=X\|Y\|Z\|ALL` |

---

## Author

**Sergio Escalera Canto**
Master's in Engineering — Mechatronics & Robotics
TecNM — Instituto Tecnológico Superior de San Andrés Tuxtla, Veracruz, México
2025

---

## License

MIT License — see [LICENSE](LICENSE) for details.

---

## Related Projects

- [`robot-crs5-control`](../robot-crs5-control) — 5-DOF robotic arm control system (Master's thesis)
- [`neuro-acces-biosignals`](../neuro-acces-biosignals) — ECG/EMG/EEG vital signs monitor
- [`servomotor-tre-ts3252`](../servomotor-tre-ts3252) — DC servomotor control with S-curve and fuzzy logic
- [`ieee-robot-arm-6dof`](../ieee-robot-arm-6dof) — 6-DOF servo robot arm with PyQt6 GUI
