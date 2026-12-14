
import numpy as np
import matplotlib.pyplot as plt

from trajectory import simulate
from sensor_model import simulate_accelerometer, simulate_barometer
from calibration import estimate_bias
from kalman_filter import KalmanFilter1D


# 1. Generate simulated reference trajectory
time, altitude, velocity, acceleration = simulate()

dt = time[1] - time[0]
g = 9.81


# 2. Generate synthetic sensor measurements
accel_measured = simulate_accelerometer(acceleration)
baro_measured = simulate_barometer(altitude)


# 3. Estimate and correct sensor biases
# Note: This uses simulation reference data.
# It is not yet a real-hardware calibration method.

accel_bias = 0.0
baro_bias = estimate_bias(baro_measured, altitude)

accel_calibrated = accel_measured - accel_bias
baro_calibrated = baro_measured - baro_bias


# 4. Convert accelerometer specific force into net acceleration
vertical_acceleration = accel_calibrated - g


# 5. Integrate acceleration to estimate velocity
accel_velocity = np.zeros(len(time))

for i in range(1, len(time)):
    accel_velocity[i] = (
        accel_velocity[i - 1]
        + 0.5 * (
            vertical_acceleration[i - 1]
            + vertical_acceleration[i]
        ) * dt
    )


# 6. Initialize Kalman filter
sigma_a = 0.5

kf = KalmanFilter1D(
    dt=dt,
    process_noise=sigma_a**2,
    measurement_noise=0.8**2
)

kf.x = np.array([
    [baro_calibrated[0]],
    [0.0]
])

kf.P = np.diag([
    0.8**2,
    1.0
])


# 7. Run Kalman filter
estimated_altitude = [kf.get_state()[0]]
estimated_velocity = [kf.get_state()[1]]

for i in range(1, len(time)):

    kf.predict(vertical_acceleration[i])
    kf.update(baro_calibrated[i])

    h, v = kf.get_state()

    estimated_altitude.append(h)
    estimated_velocity.append(v)


estimated_altitude = np.array(estimated_altitude)
estimated_velocity = np.array(estimated_velocity)


# 8. Calculate RMSE values
def calculate_rmse(estimated, reference):
    return np.sqrt(np.mean((estimated - reference)**2))


raw_baro_rmse = calculate_rmse(baro_measured, altitude)
calibrated_baro_rmse = calculate_rmse(baro_calibrated, altitude)
kalman_altitude_rmse = calculate_rmse(estimated_altitude, altitude)

accel_velocity_rmse = calculate_rmse(accel_velocity, velocity)
kalman_velocity_rmse = calculate_rmse(estimated_velocity, velocity)


# 9. Display results
print("ORION SENSOR FUSION COMPARISON")
print("------------------------------")

print("\nALTITUDE ESTIMATION")
print("Raw barometer RMSE:",
      round(raw_baro_rmse, 4), "m")

print("Calibrated barometer RMSE:",
      round(calibrated_baro_rmse, 4), "m")

print("Kalman altitude RMSE:",
      round(kalman_altitude_rmse, 4), "m")


print("\nVELOCITY ESTIMATION")
print("Accelerometer integration RMSE:",
      round(accel_velocity_rmse, 4), "m/s")

print("Kalman velocity RMSE:",
      round(kalman_velocity_rmse, 4), "m/s")


# 10. Plot altitude comparison
fig, axes = plt.subplots(2, 1, figsize=(13, 9))

axes[0].plot(
    time, altitude,
    label="True altitude",
    linewidth=2
)

axes[0].plot(
    time, baro_measured,
    label="Raw barometer",
    alpha=0.3
)

axes[0].plot(
    time, baro_calibrated,
    label="Calibrated barometer",
    alpha=0.5
)

axes[0].plot(
    time, estimated_altitude,
    label="Kalman estimate",
    linewidth=1.5
)

axes[0].set_title("ORION - Altitude Comparison")
axes[0].set_ylabel("Altitude (m)")
axes[0].legend()
axes[0].grid()


# 11. Plot velocity comparison
axes[1].plot(
    time, velocity,
    label="True velocity",
    linewidth=2
)

axes[1].plot(
    time, accel_velocity,
    label="Accelerometer integration",
    alpha=0.7
)

axes[1].plot(
    time, estimated_velocity,
    label="Kalman estimate",
    linewidth=1.5
)

axes[1].set_title("ORION - Velocity Comparison")
axes[1].set_xlabel("Time (s)")
axes[1].set_ylabel("Velocity (m/s)")
axes[1].legend()
axes[1].grid()

plt.tight_layout()
plt.show()
