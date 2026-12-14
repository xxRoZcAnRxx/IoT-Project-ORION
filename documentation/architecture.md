# ORION — System Architecture

**Status:** Initial logical architecture; electrical design pending component verification.

## Logical data flow

```text
MPU6050 ─┐
BMP280 ──┼──> ESP32 acquisition and timestamping
GPS ─────┘              │
                         ├──> OLED status display
                         ├──> MicroSD data logger
                         └──> USB serial telemetry
                                      │
                                      v
                              Laptop ground station
                                      │
                                      v
                           Python analysis and plots

Python simulation ──> synthetic sensor data ──> filtering/estimation tests
```

## Interfaces to verify
| Device | Expected interface | Notes |
|---|---|---|
| MPU6050 | I2C | Confirm module supply and logic-level requirements |
| BMP280 | I2C or SPI | I2C preferred for initial integration |
| SSD1306 OLED | I2C | Confirm address and module voltage |
| NEO6MV2 GPS | UART | Confirm baud rate and module logic levels |
| MicroSD module | SPI | Confirm module regulation/level shifting |
| Laptop | USB serial | ESP32 development-board USB-UART bridge |

## Design decisions still open
- Exact module variants and pin labels.
- ESP32 pin allocation and boot-strapping restrictions.
- I2C address confirmation.
- SPI chip-select and bus allocation.
- UART port and baud rate.
- Power budget and regulator design.
- Data record schema and timestamp policy.
- Measured acquisition rates.

Do not wire the complete system until exact purchased boards and their documentation have been checked. The final pin map belongs in [pinout.md](pinout.md).
