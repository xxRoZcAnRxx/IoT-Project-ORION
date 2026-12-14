
import numpy as np

from trajectory import simulate
from sensor_model import (
    simulate_accelerometer,
    simulate_barometer
)

time, altitude, velocity, acceleration = simulate()

# Ideal specific force: prescribed upward acceleration
ideal_specific_force = acceleration

# Generate artificial sensor measurements
accel_measured = simulate_accelerometer(
    ideal_specific_force
)

altitude_measured = simulate_barometer(
    altitude
)

print("ORION SENSOR TEST")
print("-----------------")

print(
    "Accelerometer mean error:",
    round(np.mean(accel_measured - ideal_specific_force), 3),
    "m/s²"
)

print(
    "Barometer mean error:",
    round(np.mean(altitude_measured - altitude), 3),
    "m"
)

print(
    "Accelerometer standard deviation:",
    round(np.std(accel_measured - ideal_specific_force), 3),
    "m/s²"
)

print(
    "Barometer standard deviation:",
    round(np.std(altitude_measured - altitude), 3),
    "m"
)
