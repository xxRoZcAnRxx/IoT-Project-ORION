
import numpy as np
import matplotlib.pyplot as plt

from trajectory import simulate
from sensor_model import simulate_accelerometer, simulate_barometer
from filtering import moving_average

# 1. Generate ideal signals
time, altitude, velocity, acceleration = simulate()

# 2. Generate noisy measurements
accel_measured = simulate_accelerometer(acceleration)
altitude_measured = simulate_barometer(altitude)

# 3. Filter measured signals
accel_filtered = moving_average(accel_measured, 10)
altitude_filtered = moving_average(altitude_measured, 10)

# 4. Filter ideal signals for a fair comparison
accel_ideal_filtered = moving_average(acceleration, 10)
altitude_ideal_filtered = moving_average(altitude, 10)

# 5. Evaluate noise
print("ORION FILTERING TEST")
print("--------------------")

print("Accelerometer noise before:",
      round(np.std(accel_measured - acceleration), 4))

print("Accelerometer noise after:",
      round(np.std(accel_filtered - accel_ideal_filtered), 4))

print("Barometer noise before:",
      round(np.std(altitude_measured - altitude), 4))

print("Barometer noise after:",
      round(np.std(altitude_filtered - altitude_ideal_filtered), 4))

# 6. Plot results
fig, axes = plt.subplots(2, 1, figsize=(12, 8))

axes[0].plot(time, accel_measured, label="Raw accelerometer", alpha=0.4)
axes[0].plot(time, accel_filtered, label="Filtered accelerometer")
axes[0].set_ylabel("Specific force (m/s²)")
axes[0].set_title("Accelerometer noise reduction")
axes[0].legend()
axes[0].grid()

axes[1].plot(time, altitude_measured, label="Raw barometer", alpha=0.4)
axes[1].plot(time, altitude_filtered, label="Filtered barometer")
axes[1].set_ylabel("Altitude (m)")
axes[1].set_xlabel("Time (s)")
axes[1].set_title("Barometer noise reduction")
axes[1].legend()
axes[1].grid()

plt.tight_layout()
plt.show()