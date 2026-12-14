# Project ORION — Intelligent Rocket Flight Computer

An ESP32-based experimental avionics measurement and data-logging prototype for sensor acquisition, local storage, USB telemetry, trajectory simulation, and post-test analysis.

> **Safety and scope:** ORION is an educational laboratory prototype for bench testing, simulated trajectories, and non-powered experiments. It is not certified or flight-qualified. It does not include propulsion, ignition, or launch-control systems.

## Objectives
- Acquire acceleration and angular-rate data from an MPU6050.
- Measure pressure and temperature using a BMP280.
- Obtain supplementary position, speed, and time data from a NEO-6M GPS receiver.
- Display selected measurements on an SSD1306 OLED.
- Record timestamped measurements to MicroSD.
- Stream telemetry to a laptop over USB serial.
- Simulate theoretical vertical motion and synthetic sensor data in Python.
- Explore filtering, state estimation, and sensor anomaly detection.
- Document validation procedures, results, and limitations.

## Repository structure
- `documentation/` — requirements, architecture, pinout, roadmap, report
- `firmware/` — ESP32 embedded software
- `simulation/` — motion and synthetic-sensor simulations
- `ground_station/` — laptop telemetry and visualization
- `analysis/` — filtering, estimation, and data analysis
- `data/` — small example datasets and data documentation
- `tests/` — hardware and software validation
- `presentation/` — final presentation material

## Planned hardware
| Component | Role |
|---|---|
| ESP32-WROOM-32 DevKit | Main controller |
| MPU6050 | Accelerometer and gyroscope |
| BMP280 | Pressure and temperature |
| NEO6MV2 / NEO-6M | Supplementary GPS |
| SSD1306 OLED | Local display |
| MicroSD SPI module + card | Data logging |
| ADXL345 (optional) | Accelerometer comparison |

Exact module variants, electrical compatibility, pin assignments, and power design must be verified before wiring or ordering.

## Schedule
The project follows a strict 14-day demonstrator schedule. See [the roadmap](documentation/roadmap.md) and [system requirements](documentation/system_requirements.md).

## Development environment
- ESP32 firmware: Arduino framework / PlatformIO or Arduino IDE
- Python: NumPy, Pandas, SciPy, Matplotlib
- Version control: Git and GitHub

## Data integrity
Clearly label every dataset as **measured**, **simulated**, or **estimated**. Never present simulated data as experimental results. Record sensor configuration, sampling rates, calibration assumptions, and test conditions.

## Current status
Initial documentation and repository structure. Hardware procurement and implementation are pending.
