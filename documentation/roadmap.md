# ORION — 14-Day Roadmap

This is a strict two-week demonstrator plan. Hardware procurement and delivery are external dependencies; simulation and documentation should proceed in parallel.

| Day | Focus | Required output |
|---|---|---|
| 1 | Requirements and repository | Requirements, architecture outline, GitHub structure |
| 2 | Interfaces and development setup | Toolchain check, interface/pin plan draft |
| 3 | Motion simulation | Python vertical-motion simulation and plots |
| 4 | Sensor models and filtering | Synthetic noisy data and initial filters |
| 5 | IMU bring-up | MPU6050 readings and stationary-noise log |
| 6 | Barometer and GPS | BMP280 and GPS acquisition tests |
| 7 | Display and storage | OLED status and MicroSD logging |
| 8 | Embedded integration | Integrated acquisition firmware |
| 9 | Ground station | USB serial receiver and live plots |
| 10 | Analysis | Filtering, estimation demonstration, anomaly injection |
| 11 | Validation | Test matrix with actual evidence |
| 12 | Technical report | Draft report with diagrams and results |
| 13 | Presentation | Slides and demonstration script |
| 14 | Rehearsal and freeze | Reproducible final demonstration and release |

## Working rules
- Start simulation and documentation before hardware arrives.
- Test each module independently before integration.
- Keep a known-working firmware version.
- Record actual sampling rates and test conditions.
- Clearly distinguish measured, simulated, and estimated data.
- Freeze feature development on Day 14; prioritize a reliable demonstration over optional features.

## Daily evidence
Each day should produce at least one committed artifact: code, a test record, a diagram, a plot, or a report section.
