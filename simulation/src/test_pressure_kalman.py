
import numpy as np
import matplotlib.pyplot as plt

from kalman_filter_bias import KalmanFilterBias1D
from pressure_model import (
    altitude_to_pressure,
    pressure_to_relative_altitude
)
from realistic_calibration import estimate_accelerometer_bias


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

# Illustrative noise assumptions, not measured hardware specifications
acceleration_noise_std = 0.10
pressure_noise_std = 5.0

seed = 123
rng = np.random.default_rng(seed)


# ==================================================
# 2. STATIONARY SENSOR CALIBRATION
# ==================================================

true_accelerometer_bias = 0.15

calibration_acceleration = (
    gravity
    + true_accelerometer_bias
    + rng.normal(
        0,
        acceleration_noise_std,
        calibration_samples
    )
)

calibration_pressure = (
    reference_pressure
    + rng.normal(
        0,
        pressure_noise_std,
        calibration_samples
    )
)

estimated_accelerometer_bias = estimate_accelerometer_bias(
    calibration_acceleration,
    gravity
)

estimated_reference_pressure = np.mean(calibration_pressure)


# ==================================================
# 3. SYNTHETIC TRAJECTORY
# ==================================================

time = np.arange(simulation_samples) * dt

true_altitude = np.zeros(simulation_samples)
true_velocity = np.zeros(simulation_samples)
true_specific_force = np.zeros(simulation_samples)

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
    true_specific_force[i] = specific_force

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
# 4. SIMULATE SENSOR MEASUREMENTS
# ==================================================

measured_acceleration = (
    true_specific_force
    + true_accelerometer_bias
    + rng.normal(
        0,
        acceleration_noise_std,
        simulation_samples
    )
)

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
# 5. SENSOR CALIBRATION AND PRESSURE CONVERSION
# ==================================================

calibrated_acceleration = (
    measured_acceleration
    - estimated_accelerometer_bias
)

pressure_altitude = pressure_to_relative_altitude(
    measured_pressure,
    estimated_reference_pressure
)


# ==================================================
# 6. PRESSURE MEASUREMENT UNCERTAINTY
# ==================================================

altitude_sensitivity = (
    44330.0 * 0.190294957 / reference_pressure
)

effective_pressure_variance = (
    pressure_noise_std**2
    * (1.0 + 1.0 / calibration_samples)
)

altitude_measurement_variance = (
    altitude_sensitivity**2
    * effective_pressure_variance
)


# ==================================================
# 7. THREE-STATE KALMAN FILTER
# ==================================================

kf = KalmanFilterBias1D(
    dt=dt,
    acceleration_noise=0.5,
    bias_noise=0.003,
    measurement_noise=altitude_measurement_variance
)

# State: altitude, velocity, residual accelerometer bias

kf.x = np.array([
    [pressure_altitude[0]],
    [0.0],
    [0.0]
])

kf.P = np.diag([
    altitude_measurement_variance,
    1.0,
    0.5**2
])

estimated_altitude = np.zeros(simulation_samples)
estimated_velocity = np.zeros(simulation_samples)
estimated_bias = np.zeros(simulation_samples)

estimated_altitude[0] = pressure_altitude[0]

for i in range(1, simulation_samples):

    kf.predict(
        calibrated_acceleration[i - 1],
        gravity=gravity
    )

    kf.update(pressure_altitude[i])

    state = kf.get_state()

    estimated_altitude[i] = state[0]
    estimated_velocity[i] = state[1]
    estimated_bias[i] = state[2]


# ==================================================
# 8. PERFORMANCE EVALUATION
# ==================================================

pressure_altitude_rmse = np.sqrt(
    np.mean(
        (pressure_altitude - true_altitude)**2
    )
)

kalman_altitude_rmse = np.sqrt(
    np.mean(
        (estimated_altitude - true_altitude)**2
    )
)

kalman_velocity_rmse = np.sqrt(
    np.mean(
        (estimated_velocity - true_velocity)**2
    )
)

true_residual_bias = (
    true_accelerometer_bias
    - estimated_accelerometer_bias
)

final_bias_error = (
    estimated_bias[-1]
    - true_residual_bias
)

altitude_improvement = (
    (pressure_altitude_rmse - kalman_altitude_rmse)
    / pressure_altitude_rmse
    * 100
)


# ==================================================
# 9. RESULTS
# ==================================================

print("\nORION - PRESSURE + KALMAN FILTER TEST")
print("-------------------------------------")

print(f"Random seed: {seed}")

print("\nCALIBRATION")
print(
    f"True accelerometer bias: "
    f"{true_accelerometer_bias:.4f} m/s²"
)
print(
    f"Estimated accelerometer bias: "
    f"{estimated_accelerometer_bias:.4f} m/s²"
)
print(f"True reference pressure: {reference_pressure:.2f} Pa")
print(
    f"Estimated reference pressure: "
    f"{estimated_reference_pressure:.2f} Pa"
)

print("\nMEASUREMENT MODEL")
print(
    f"Pressure noise standard deviation: "
    f"{pressure_noise_std:.2f} Pa"
)
print(
    f"Approximate altitude measurement standard deviation: "
    f"{np.sqrt(altitude_measurement_variance):.4f} m"
)

print("\nALTITUDE PERFORMANCE")
print(
    f"Pressure-only altitude RMSE: "
    f"{pressure_altitude_rmse:.4f} m"
)
print(
    f"Kalman altitude RMSE: "
    f"{kalman_altitude_rmse:.4f} m"
)
print(
    f"Altitude RMSE improvement: "
    f"{altitude_improvement:.2f}%"
)

print("\nVELOCITY PERFORMANCE")
print(
    f"Kalman velocity RMSE: "
    f"{kalman_velocity_rmse:.4f} m/s"
)

print("\nBIAS ESTIMATION")
print(
    f"True residual bias: "
    f"{true_residual_bias:.4f} m/s²"
)
print(
    f"Final estimated bias: "
    f"{estimated_bias[-1]:.4f} m/s²"
)
print(
    f"Final bias estimation error: "
    f"{final_bias_error:.4f} m/s²"
)


# ==================================================
# 10. VISUALIZATION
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
    pressure_altitude,
    label="Pressure-only altitude",
    alpha=0.7
)

plt.plot(
    time,
    estimated_altitude,
    label="Kalman altitude",
    linewidth=2
)

plt.xlabel("Time (s)")
plt.ylabel("Altitude (m)")
plt.title("ORION - Pressure and Kalman Altitude Estimation")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()


plt.figure(figsize=(11, 6))

plt.plot(
    time,
    true_velocity,
    label="True velocity",
    linewidth=2
)

plt.plot(
    time,
    estimated_velocity,
    label="Kalman velocity"
)

plt.xlabel("Time (s)")
plt.ylabel("Velocity (m/s)")
plt.title("ORION - Kalman Velocity Estimation")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()


plt.figure(figsize=(11, 6))

plt.axhline(
    true_residual_bias,
    linestyle="--",
    label="True residual bias"
)

plt.plot(
    time,
    estimated_bias,
    label="Estimated bias"
)

plt.xlabel("Time (s)")
plt.ylabel("Accelerometer bias (m/s²)")
plt.title("ORION - Accelerometer Bias Estimation")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()

plt.show()
