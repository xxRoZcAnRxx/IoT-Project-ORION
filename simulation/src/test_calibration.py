
import numpy as np

from trajectory import simulate
from sensor_model import simulate_accelerometer, simulate_barometer
from calibration import estimate_bias, calibrate

# Generate ideal signals
time, altitude, velocity, acceleration = simulate()

# Generate simulated measurements
accel_measured = simulate_accelerometer(acceleration)
altitude_measured = simulate_barometer(altitude)

# Estimate sensor biases using known references
accel_bias = estimate_bias(accel_measured, acceleration)
barometer_bias = estimate_bias(altitude_measured, altitude)

# Correct the measurements
accel_calibrated = calibrate(accel_measured, accel_bias)
altitude_calibrated = calibrate(altitude_measured, barometer_bias)

# Evaluate calibration
print("ORION CALIBRATION TEST")
print("----------------------")

print("Estimated accelerometer bias:",
      round(accel_bias, 4), "m/s²")

print("Estimated barometer bias:",
      round(barometer_bias, 4), "m")

print("Accelerometer error before:",
      round(np.mean(accel_measured - acceleration), 4))

print("Accelerometer error after:",
      round(np.mean(accel_calibrated - acceleration), 4))

print("Barometer error before:",
      round(np.mean(altitude_measured - altitude), 4))

print("Barometer error after:",
      round(np.mean(altitude_calibrated - altitude), 4))