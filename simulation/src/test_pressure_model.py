
import numpy as np
import matplotlib.pyplot as plt

from pressure_model import (
    altitude_to_pressure,
    pressure_to_relative_altitude
)

# ==================================================
# 1. CONFIGURATION
# ==================================================

dt = 0.01
gravity = 9.81

calibration_duration = 10.0
simulation_duration = 10.0

calibration_samples = int(calibration_duration / dt)
simulation_samples = int(simulation_duration / dt)

reference_pressure = 101325.0

# Illustrative pressure noise, not a measured BMP280 specification
pressure_noise_std = 5.0

seed = 123
rng = np.random.default_rng(seed)

# ==================================================
# 2. STATIONARY PRESSURE CALIBRATION
# ==================================================

calibration_pressure = (
    reference_pressure
    + rng.normal(
        0,
        pressure_noise_std,
        calibration_samples
    )
)

estimated_reference_pressure = np.mean(
    calibration_pressure
)

# ==================================================
# 3. SYNTHETIC TRAJECTORY
# ==================================================

time = np.arange(simulation_samples) * dt

true_altitude = np.zeros(simulation_samples)
true_velocity = np.zeros(simulation_samples)

altitude = 0.0
velocity = 0.0
landed = False

for i, t in enumerate(time):

    if landed:
        specific_force = gravity
    elif t < 1.0:
        specific_force = gravity
    elif t < 5.0:
        specific_force = 15.0
    else:
        specific_force = 0.0

    true_altitude[i] = altitude
    true_velocity[i] = velocity

    acceleration = specific_force - gravity

    next_altitude = (
        altitude
        + velocity * dt
        + 0.5 * acceleration * dt**2
    )

    next_velocity = velocity + acceleration * dt

    if not landed and t >= 5.0 and next_altitude <= 0:
        next_altitude = 0.0
        next_velocity = 0.0
        landed = True

    altitude = next_altitude
    velocity = next_velocity

# ==================================================
# 4. GENERATE PRESSURE MEASUREMENTS
# ==================================================

ideal_pressure = altitude_to_pressure(
    true_altitude,
    reference_pressure
)

measured_pressure = (
    ideal_pressure
    + rng.normal(
        0,
        pressure_noise_std,
        simulation_samples
    )
)

# ==================================================
# 5. PRESSURE TO RELATIVE ALTITUDE
# ==================================================

estimated_altitude = pressure_to_relative_altitude(
    measured_pressure,
    estimated_reference_pressure
)

# ==================================================
# 6. PERFORMANCE EVALUATION
# ==================================================

altitude_rmse = np.sqrt(
    np.mean(
        (estimated_altitude - true_altitude)**2
    )
)

altitude_error = estimated_altitude - true_altitude

print("\nORION - REALISTIC PRESSURE MEASUREMENT TEST")
print("-------------------------------------------")

print(f"True reference pressure: {reference_pressure:.2f} Pa")

print(
    f"Estimated reference pressure: "
    f"{estimated_reference_pressure:.2f} Pa"
)

print(
    f"Pressure noise standard deviation: "
    f"{pressure_noise_std:.2f} Pa"
)

print(f"\nAltitude RMSE: {altitude_rmse:.4f} m")

print(
    f"Mean altitude error: "
    f"{np.mean(altitude_error):.4f} m"
)

print(
    f"Altitude error standard deviation: "
    f"{np.std(altitude_error):.4f} m"
)

# ==================================================
# 7. VISUALIZATION
# ==================================================

plt.figure(figsize=(11, 6))

plt.plot(
    time,
    true_altitude,
    label="True altitude",
    linewidth=2
)

plt.plot(
    time,
    estimated_altitude,
    label="Pressure-derived altitude",
    alpha=0.8
)

plt.xlabel("Time (s)")
plt.ylabel("Altitude (m)")
plt.title("ORION - BMP280 Pressure-Based Altitude Estimation")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()

plt.show()
