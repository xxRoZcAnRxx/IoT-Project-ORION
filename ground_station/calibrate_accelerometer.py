
import serial
import numpy as np
import json
import time
from pathlib import Path

# ==========================================
# ORION - ACCELEROMETER CALIBRATION
# ==========================================

PORT = "COM6"
BAUD = 115200

SAMPLES_REQUIRED = 100
OUTPUT_FILE = Path(__file__).parent / "accelerometer_calibration.json"

GRAVITY = 9.80665

print("=" * 45)
print(" ORION ACCELEROMETER CALIBRATION")
print("=" * 45)

print("\nPlace the ESP32 on a stable, flat surface.")
print("Do not touch or move it during calibration.")
input("\nPress ENTER when ready...")

samples = []

try:
    with serial.Serial(PORT, BAUD, timeout=2) as esp32:

        time.sleep(2)

        print("\nCollecting stationary measurements...")

        while len(samples) < SAMPLES_REQUIRED:

            line = esp32.readline().decode(
                "utf-8", errors="replace"
            ).strip()

            if not line.startswith("DATA,"):
                continue

            fields = line.split(",")

            if len(fields) != 8:
                continue

            try:
                ax, ay, az = map(float, fields[3:6])
            except ValueError:
                continue

            samples.append([ax, ay, az])

            print(
                f"\rSamples: {len(samples)}/{SAMPLES_REQUIRED}",
                end=""
            )

except serial.SerialException as error:
    print("\nSerial error:", error)
    raise SystemExit(1)

data = np.array(samples)

# Mean measured acceleration vector
mean_acceleration = np.mean(data, axis=0)

# Standard deviation on each axis
std_acceleration = np.std(data, axis=0, ddof=1)

# Mean vector magnitude
mean_magnitude = np.linalg.norm(mean_acceleration)

# Direction of gravity in sensor coordinates
gravity_direction = mean_acceleration / mean_magnitude

# Bias magnitude error
magnitude_error = mean_magnitude - GRAVITY

# Estimated bias assuming gravity magnitude is correct
bias_estimate = (
    mean_acceleration - GRAVITY * gravity_direction
)

# Save calibration parameters
calibration = {
    "method": "stationary_gravity_magnitude",
    "samples": SAMPLES_REQUIRED,
    "gravity_reference_m_s2": GRAVITY,
    "mean_acceleration_m_s2": mean_acceleration.tolist(),
    "axis_standard_deviation_m_s2": std_acceleration.tolist(),
    "gravity_direction": gravity_direction.tolist(),
    "magnitude_error_m_s2": float(magnitude_error),
    "estimated_bias_m_s2": bias_estimate.tolist()
}

OUTPUT_FILE.write_text(
    json.dumps(calibration, indent=4),
    encoding="utf-8"
)

print("\n\n========== CALIBRATION RESULTS ==========")

print("Mean acceleration:")
print(mean_acceleration)

print("\nAxis standard deviations:")
print(std_acceleration)

print("\nMeasured gravity magnitude:")
print(f"{mean_magnitude:.5f} m/s²")

print("\nMagnitude error:")
print(f"{magnitude_error:.5f} m/s²")

print("\nEstimated bias:")
print(bias_estimate)

print("\nCalibration saved to:")
print(OUTPUT_FILE)

print("\n=========================================")
