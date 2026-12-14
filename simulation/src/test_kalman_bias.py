
import numpy as np
import matplotlib.pyplot as plt

from trajectory import simulate
from sensor_model import simulate_accelerometer, simulate_barometer
from calibration import estimate_bias

from kalman_filter import KalmanFilter1D
from kalman_filter_bias import KalmanFilterBias1D


# 1. Generate simulated trajectory
time, altitude, velocity, acceleration = simulate()

dt = time[1] - time[0]
g = 9.81


# 2. Generate sensor measurements
accel_measured = simulate_accelerometer(
    acceleration,
    seed=123
)

baro_measured = simulate_barometer(
    altitude,
    seed=456
)


# 3. Deliberately leave accelerometer bias uncorrected
# This allows the new filter to estimate it.

baro_bias = estimate_bias(baro_measured, altitude)
baro_calibrated = baro_measured - baro_bias


# 4. Accelerometer-only velocity integration
vertical_acceleration = accel_measured - g

accel_velocity = np.zeros(len(time))

for i in range(1, len(time)):
    accel_velocity[i] = (
        accel_velocity[i - 1]
        + 0.5 * (
            vertical_acceleration[i - 1]
            + vertical_acceleration[i]
        ) * dt
    )


# 5. Existing 2-state Kalman filter
kf2 = KalmanFilter1D(
    dt=dt,
    process_noise=0.5**2,
    measurement_noise=0.8**2
)

kf2.x = np.array([
    [baro_calibrated[0]],
    [0.0]
])

kf2.P = np.diag([0.8**2, 1.0])

altitude_2state = [kf2.get_state()[0]]
velocity_2state = [kf2.get_state()[1]]

for i in range(1, len(time)):

    kf2.predict(vertical_acceleration[i])
    kf2.update(baro_calibrated[i])

    h, v = kf2.get_state()

    altitude_2state.append(h)
    velocity_2state.append(v)

altitude_2state = np.array(altitude_2state)
velocity_2state = np.array(velocity_2state)


# 6. New 3-state Kalman filter
kf3 = KalmanFilterBias1D(
    dt=dt,
    acceleration_noise=0.5,
    bias_noise=0.003,
    measurement_noise=0.8**2
)

kf3.x = np.array([
    [baro_calibrated[0]],
    [0.0],
    [0.0]
])

altitude_3state = [kf3.get_state()[0]]
velocity_3state = [kf3.get_state()[1]]
estimated_bias = [kf3.get_state()[2]]

for i in range(1, len(time)):

    kf3.predict(accel_measured[i], gravity=g)
    kf3.update(baro_calibrated[i])

    h, v, b = kf3.get_state()

    altitude_3state.append(h)
    velocity_3state.append(v)
    estimated_bias.append(b)

altitude_3state = np.array(altitude_3state)
velocity_3state = np.array(velocity_3state)
estimated_bias = np.array(estimated_bias)
print("\nBIAS ESTIMATION CHECK")
print("---------------------")

print("Initial bias:", round(estimated_bias[0], 4))
print("Bias at 5 seconds:", round(
    estimated_bias[min(int(5 / dt), len(estimated_bias)-1)], 4
))
print("Bias at 10 seconds:", round(
    estimated_bias[min(int(10 / dt), len(estimated_bias)-1)], 4
))
print("Bias at 20 seconds:", round(
    estimated_bias[min(int(20 / dt), len(estimated_bias)-1)], 4
))
print("Final bias:", round(estimated_bias[-1], 4))


# 7. Calculate RMSE
def rmse(estimate, reference):
    return np.sqrt(np.mean((estimate - reference)**2))


print("ORION - 3-STATE KALMAN FILTER")
print("-----------------------------")

print("\nALTITUDE RMSE")
print("2-state:", round(rmse(altitude_2state, altitude), 4), "m")
print("3-state:", round(rmse(altitude_3state, altitude), 4), "m")

print("\nVELOCITY RMSE")
print("Accelerometer integration:",
      round(rmse(accel_velocity, velocity), 4), "m/s")

print("2-state:", round(rmse(velocity_2state, velocity), 4), "m/s")
print("3-state:", round(rmse(velocity_3state, velocity), 4), "m/s")

print("\nACCELEROMETER BIAS")
print("Actual simulated bias: 0.15 m/s²")
print("Final estimated bias:",
      round(estimated_bias[-1], 4), "m/s²")


# 8. Plot results
fig, axes = plt.subplots(3, 1, figsize=(13, 12))

axes[0].plot(time, altitude, label="True altitude", linewidth=2)
axes[0].plot(time, altitude_2state, label="2-state Kalman")
axes[0].plot(time, altitude_3state, label="3-state Kalman")
axes[0].set_title("ORION - Altitude Estimation")
axes[0].set_ylabel("Altitude (m)")
axes[0].legend()
axes[0].grid()

axes[1].plot(time, velocity, label="True velocity", linewidth=2)
axes[1].plot(time, accel_velocity, label="Accelerometer integration")
axes[1].plot(time, velocity_2state, label="2-state Kalman")
axes[1].plot(time, velocity_3state, label="3-state Kalman")
axes[1].set_title("ORION - Velocity Estimation")
axes[1].set_ylabel("Velocity (m/s)")
axes[1].legend()
axes[1].grid()

axes[2].plot(time, estimated_bias, label="Estimated accelerometer bias")
axes[2].axhline(0.15, linestyle="--", label="Actual simulated bias")
axes[2].set_title("ORION - Accelerometer Bias Estimation")
axes[2].set_xlabel("Time (s)")
axes[2].set_ylabel("Bias (m/s²)")
axes[2].legend()
axes[2].grid()

plt.tight_layout()
plt.show()
