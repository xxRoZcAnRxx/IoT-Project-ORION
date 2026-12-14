
import sys
import numpy as np
import matplotlib.pyplot as plt

from kalman_filter_bias import KalmanFilterBias1D
from realistic_calibration import (
    estimate_accelerometer_bias,
    estimate_barometer_reference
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

true_accel_bias = 0.15
true_baro_bias = 1.5

accel_noise_std = 0.10
baro_noise_std = 0.80

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 12345

print(f"\nRandom seed: {seed}")

rng = np.random.default_rng(seed)

# ==================================================
# 2. STATIONARY CALIBRATION DATA
# ==================================================

accel_calibration = (
    gravity
    + true_accel_bias
    + rng.normal(0, accel_noise_std, calibration_samples)
)

baro_calibration = (
    100.0
    + true_baro_bias
    + rng.normal(0, baro_noise_std, calibration_samples)
)

estimated_accel_bias = estimate_accelerometer_bias(
    accel_calibration,
    gravity
)

estimated_baro_reference = estimate_barometer_reference(
    baro_calibration
)

# ==================================================
# 3. SIMULATE THE VERTICAL TRAJECTORY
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

    net_acceleration = specific_force - gravity

    next_altitude = (
        altitude
        + velocity * dt
        + 0.5 * net_acceleration * dt**2
    )

    next_velocity = velocity + net_acceleration * dt

    if not landed and t >= 5.0 and next_altitude <= 0:
        next_altitude = 0.0
        next_velocity = 0.0
        landed = True

    altitude = next_altitude
    velocity = next_velocity

# ==================================================
# 4. GENERATE SENSOR MEASUREMENTS
# ==================================================

accel_measured = (
    true_specific_force
    + true_accel_bias
    + rng.normal(0, accel_noise_std, simulation_samples)
)

baro_measured = (
    100.0
    + true_altitude
    + true_baro_bias
    + rng.normal(0, baro_noise_std, simulation_samples)
)

# Apply stationary calibration

accel_calibrated = accel_measured - estimated_accel_bias

baro_relative = (
    baro_measured - estimated_baro_reference
)

true_residual_bias = (
    true_accel_bias - estimated_accel_bias
)

# ==================================================
# 5. INITIALIZE THE 3-STATE KALMAN FILTER
# ==================================================

kf = KalmanFilterBias1D(
    dt=dt,
    acceleration_noise=0.5,
    bias_noise=0.003,
    measurement_noise=baro_noise_std**2
)

kf.x = np.array([
    [baro_relative[0]],
    [0.0],
    [0.0]
])

kf.P = np.diag([
    baro_noise_std**2,
    1.0,
    0.5**2
])

estimated_altitude = np.zeros(simulation_samples)
estimated_velocity = np.zeros(simulation_samples)
estimated_bias = np.zeros(simulation_samples)

# ==================================================
# 6. RUN THE FILTER
# ==================================================

for i in range(simulation_samples):

    kf.predict(
        accel_calibrated[i],
        gravity=gravity
    )

    kf.update(baro_relative[i])

    state = kf.get_state()

    estimated_altitude[i] = state[0]
    estimated_velocity[i] = state[1]
    estimated_bias[i] = state[2]

# ==================================================
# 7. PERFORMANCE EVALUATION
# ==================================================

altitude_rmse = np.sqrt(
    np.mean((estimated_altitude - true_altitude)**2)
)

velocity_rmse = np.sqrt(
    np.mean((estimated_velocity - true_velocity)**2)
)

bias_error = estimated_bias[-1] - true_residual_bias

print("\nORION - REALISTIC CALIBRATION + 3-STATE KF")
print("------------------------------------------")

print("\nSTATIONARY CALIBRATION")

print(f"True accelerometer bias: {true_accel_bias:.4f} m/s²")
print(f"Estimated accelerometer bias: {estimated_accel_bias:.4f} m/s²")
print(f"True barometer bias: {true_baro_bias:.4f} m")
print(f"Estimated barometer reference: {estimated_baro_reference:.4f} m")

print("\nRESIDUAL BIAS")

print(f"True residual bias: {true_residual_bias:.4f} m/s²")
print(f"Final estimated residual bias: {estimated_bias[-1]:.4f} m/s²")
print(f"Residual bias estimation error: {bias_error:.4f} m/s²")

print("\nESTIMATION ACCURACY")

print(f"Altitude RMSE: {altitude_rmse:.4f} m")
print(f"Velocity RMSE: {velocity_rmse:.4f} m/s")

# ==================================================
# 8. PLOT 1 - ALTITUDE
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
    baro_relative,
    label="Calibrated barometer",
    alpha=0.4
)

plt.plot(
    time,
    estimated_altitude,
    label="3-state Kalman",
    linewidth=2
)

plt.title("ORION - Altitude Estimation")
plt.xlabel("Time (s)")
plt.ylabel("Altitude (m)")
plt.text(
    0.02,
    0.95,
    f"RMSE = {altitude_rmse:.4f} m",
    transform=plt.gca().transAxes,
    va="top"
)
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()

# ==================================================
# 9. PLOT 2 - VELOCITY
# ==================================================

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
    label="3-state Kalman",
    linewidth=2
)

plt.title("ORION - Velocity Estimation")
plt.xlabel("Time (s)")
plt.ylabel("Velocity (m/s)")
plt.text(
    0.02,
    0.95,
    f"RMSE = {velocity_rmse:.4f} m/s",
    transform=plt.gca().transAxes,
    va="top"
)
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()

# ==================================================
# 10. PLOT 3 - RESIDUAL ACCELEROMETER BIAS
# ==================================================

plt.figure(figsize=(11, 6))

plt.plot(
    time,
    estimated_bias,
    label="Estimated residual bias",
    linewidth=2
)

plt.axhline(
    true_residual_bias,
    linestyle="--",
    label="True residual bias"
)

plt.title("ORION - Residual Accelerometer Bias Estimation")
plt.xlabel("Time (s)")
plt.ylabel("Bias (m/s²)")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()

# ==================================================
# 11. DISPLAY ALL PLOTS
# ==================================================

plt.show()