
import numpy as np
import matplotlib.pyplot as plt

from trajectory import simulate
from sensor_model import (
    simulate_accelerometer,
    simulate_barometer
)

# Generate ideal trajectory
time, altitude, velocity, acceleration = simulate()

# Generate synthetic measurements
ideal_specific_force = acceleration

accel_measured = simulate_accelerometer(
    ideal_specific_force
)

altitude_measured = simulate_barometer(
    altitude
)

# Create comparison plots
fig, axes = plt.subplots(2, 1, figsize=(12, 8))

# Accelerometer
axes[0].plot(
    time,
    ideal_specific_force,
    label="Ideal specific force"
)

axes[0].plot(
    time,
    accel_measured,
    label="Simulated MPU6050",
    alpha=0.65
)

axes[0].set_ylabel("Specific force (m/s²)")
axes[0].set_title("ORION - Accelerometer Measurements")
axes[0].legend()
axes[0].grid()

# Barometer
axes[1].plot(
    time,
    altitude,
    label="Ideal altitude"
)

axes[1].plot(
    time,
    altitude_measured,
    label="Simulated BMP280",
    alpha=0.65
)

axes[1].set_xlabel("Time (s)")
axes[1].set_ylabel("Altitude (m)")
axes[1].set_title("ORION - Barometer Measurements")
axes[1].legend()
axes[1].grid()

plt.tight_layout()
plt.show()
