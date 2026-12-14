# Project ORION — System Requirements

- **Specification:** v0.1
- **Status:** Draft; hardware not yet purchased
- **Controller target:** ESP32-WROOM-32
- **Schedule:** 14-day prototype sprint

## 1. Purpose and scope
ORION is an experimental embedded measurement and data-logging prototype inspired by aerospace avionics. It acquires sensor measurements, timestamps and stores them, streams selected data to a laptop, and supports simulation and post-test analysis.

The prototype is intended for laboratory bench tests, simulated trajectories, and non-powered experiments. It is not certified or qualified for rocket flight.

## 2. Objectives
1. Acquire acceleration and angular-rate measurements.
2. Measure atmospheric pressure and temperature.
3. Obtain supplementary GPS position, speed, and time information.
4. Display selected measurements and system status locally.
5. Store timestamped measurements on MicroSD.
6. Stream measurements to a laptop over USB serial.
7. Simulate a theoretical vertical-motion profile.
8. Process measured and simulated data using filtering and estimation methods.
9. Detect deliberately injected abnormal sensor values.
10. Validate and document system behavior and limitations.

## 3. Hardware requirements
| ID | Component | Intended function | Status |
|---|---|---|---|
| HW-01 | ESP32-WROOM-32 DevKit | Main microcontroller | To procure |
| HW-02 | MPU6050 | 3-axis accelerometer and gyroscope | To procure |
| HW-03 | BMP280 | Pressure and temperature | To procure |
| HW-04 | NEO6MV2 GPS | Supplementary position, speed, time | To procure |
| HW-05 | SSD1306 OLED | Local display | To procure |
| HW-06 | MicroSD SPI interface | Storage interface | To procure |
| HW-07 | MicroSD card | Measurement storage | To procure |
| HW-08 | Regulated power source | Safe and stable prototype power | To design and verify |
| HW-09 | Breadboard, wires, connectors | Prototyping | To procure |
| HW-10 | Multimeter | Electrical verification | To procure/confirm |

An ADXL345 may be added as an optional comparison sensor. Exact module revisions and logic-level/power compatibility must be checked before connection.

## 4. Functional requirements
| ID | Requirement | Verification |
|---|---|---|
| FR-01 | Firmware shall acquire IMU measurements. | Stationary and controlled-rotation tests |
| FR-02 | Firmware shall acquire BMP280 pressure and temperature. | Controlled response tests |
| FR-03 | Firmware shall parse GPS messages when a valid fix is available. | GPS reception test |
| FR-04 | Each data record shall include elapsed time or a defined timestamp. | Inspect recorded records |
| FR-05 | OLED shall show selected measurements and system status. | Display test |
| FR-06 | Firmware shall log structured records to MicroSD. | Read back generated file |
| FR-07 | Firmware shall stream structured telemetry over USB serial. | Laptop parser test |
| FR-08 | Python ground station shall display incoming telemetry. | Live serial test |
| FR-09 | Python simulation shall generate a theoretical vertical-motion profile. | Inspect generated plots and data |
| FR-10 | Analysis code shall compare raw and filtered signals. | Reproducible comparison plots |
| FR-11 | A basic state estimator shall be demonstrated on simulated/reference data. | Compare estimate with known reference |
| FR-12 | Analysis shall flag deliberately injected abnormal measurements. | Fault-injection test |

## 5. Data and timing
- Data records shall use a documented schema and units.
- Timestamps shall identify their time basis (elapsed time, device clock, or GPS time).
- Sampling rates shall be measured and reported, not assumed from nominal sensor capabilities.
- Missing, invalid, or stale sensor data shall be identifiable.
- Measured, simulated, and estimated values shall never be conflated.
- Preserve raw data alongside processed results where practical.

## 6. Reliability and safety
- Firmware shall detect sensor initialization and communication failures.
- The system shall report storage failures rather than silently claiming successful logging.
- Wiring and supply voltages shall be checked against exact module documentation before powering the circuit.
- Initial development shall use USB power or a verified regulated bench supply.
- Battery operation shall only be added after power requirements and protection circuitry are verified.
- No propulsion, ignition, or launch-control functions are part of this project.

## 7. Software requirements
### Embedded firmware
Sensor interfaces and drivers; acquisition and timestamping; status/error handling; OLED display; MicroSD logging; USB serial telemetry.

### Laptop software
Serial telemetry receiver; live visualization; CSV import/export; simulation and synthetic sensor generation; filtering, estimation, and anomaly analysis.

### Development tools
VS Code; Arduino IDE or PlatformIO; Python; Git and GitHub.

## 8. Validation plan
| Test ID | Test | Expected evidence |
|---|---|---|
| T-01 | IMU stationary test | Raw readings and noise characterization |
| T-02 | IMU controlled rotation | Gyroscope response |
| T-03 | BMP280 response | Pressure/temperature readings change plausibly |
| T-04 | GPS reception | Valid parsed data when reception permits |
| T-05 | OLED | Correct status and selected values |
| T-06 | MicroSD | File created and records readable |
| T-07 | USB serial | Laptop receives parseable records |
| T-08 | Simulation | Reproducible trajectory data and plots |
| T-09 | Filtering | Raw/filtered comparison |
| T-10 | Anomaly injection | Injected fault flagged |
| T-11 | Integrated run | Sensors, display, logging and serial operate together |

Record actual results, test conditions, and limitations. Do not invent performance values.

## 9. Constraints and limitations
- Low-cost hobby sensors have finite accuracy, bandwidth, noise, and environmental tolerance.
- GPS is supplementary and is not the primary source for high-dynamic altitude estimation.
- Barometric altitude depends on pressure reference and environmental conditions.
- Sensor fusion depends on calibration, coordinate conventions, timing, and assumptions.
- A successful bench demonstration does not establish flight qualification.

## 10. Final deliverables
1. Integrated ESP32 measurement prototype.
2. Firmware source code.
3. Local display and MicroSD logging.
4. Python ground station.
5. Reproducible motion and sensor simulation.
6. Filtering/estimation and anomaly-analysis code.
7. Test procedures and actual results.
8. Technical report.
9. Final presentation and demonstration.

## 11. Requirement status
Initial status for all requirements: **Not started**.

Use: **Not started**, **In progress**, **Implemented**, **Tested**. A requirement may only be marked **Tested** when evidence from its verification procedure is recorded.
