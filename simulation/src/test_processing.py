
import numpy as np
import matplotlib.pyplot as plt

from trajectory import simulate
from sensor_model import simulate_accelerometer, simulate_barometer
from calibration import estimate_bias
from filtering import moving_average
from sensor_processing import process_sensor

# Generate ideal signals
time, altitude, velocity, acceleration = simulate()

# Generate noisy measurements
accel_measured = simulate_accelerometer(acceleration)
baro_measured = simulate_barometer(altitude)

# Estimate biases
accel_bias = estimate_bias(accel_measured, acceleration)
baro_bias = estimate_bias(baro_measured, altitude)

# Process measurements
accel_calibrated, accel_filtered = process_sensor(
    accel_measured, accel_bias
)
baro_calibrated, baro_filtered = process_sensor(
    baro_measured, baro_bias
)

# Filter ideal signals to isolate random noise
accel_ideal_filtered = moving_average(acceleration, 10)
baro_ideal_filtered = moving_average(altitude, 10)

def rmse(measured, reference):
    return np.sqrt(np.mean((measured - reference) ** 2))

print("ORION FILTER ANALYSIS")
print("---------------------")

print("Accelerometer raw RMSE:",
      round(rmse(accel_measured, acceleration), 4))

print("Accelerometer processed RMSE:",
      round(rmse(accel_filtered, acceleration), 4))

print("Accelerometer filtered noise:",
      round(np.std(accel_filtered - accel_ideal_filtered), 4))

print("Accelerometer smoothing distortion:",
      round(rmse(accel_ideal_filtered, acceleration), 4))

print()

print("Barometer raw RMSE:",
      round(rmse(baro_measured, altitude), 4))

print("Barometer processed RMSE:",
      round(rmse(baro_filtered, altitude), 4))

print("Barometer filtered noise:",
      round(np.std(baro_filtered - baro_ideal_filtered), 4))

print("Barometer smoothing distortion:",
      round(rmse(baro_ideal_filtered, altitude), 4))


# MATPLOTLIB VISUALIZATION
fig, axes = plt.subplots(4, 1, figsize=(13, 14))

# 1. Accelerometer: complete signal
axes[0].plot(time, acceleration, label="Ideal", linewidth=2)
axes[0].plot(time, accel_measured, label="Raw measurement", alpha=0.35)
axes[0].plot(time, accel_filtered, label="Calibrated + filtered")
axes[0].set_title("Accelerometer - Complete Signal")
axes[0].set_ylabel("Specific force (m/s²)")
axes[0].legend()
axes[0].grid()

# 2. Accelerometer: first transition
axes[1].plot(time, acceleration, label="Ideal", linewidth=2)
axes[1].plot(time, accel_filtered, label="Processed")
axes[1].set_xlim(0.7, 1.3)
axes[1].set_title("Accelerometer - First Transition")
axes[1].set_ylabel("Specific force (m/s²)")
axes[1].legend()
axes[1].grid()

# 3. Accelerometer: second transition
axes[2].plot(time, acceleration, label="Ideal", linewidth=2)
axes[2].plot(time, accel_filtered, label="Processed")
axes[2].set_xlim(4.7, 5.3)
axes[2].set_title("Accelerometer - Second Transition")
axes[2].set_ylabel("Specific force (m/s²)")
axes[2].legend()
axes[2].grid()

# 4. Barometer
axes[3].plot(time, altitude, label="Ideal altitude", linewidth=2)
axes[3].plot(time, baro_measured, label="Raw measurement", alpha=0.35)
axes[3].plot(time, baro_filtered, label="Calibrated + filtered")
axes[3].set_title("Barometer - Complete Signal")
axes[3].set_xlabel("Time (s)")
axes[3].set_ylabel("Altitude (m)")
axes[3].legend()
axes[3].grid()

plt.tight_layout()
plt.show()
