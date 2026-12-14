
import numpy as np

from kalman_filter_bias import KalmanFilterBias1D
from pressure_model import (
    altitude_to_pressure,
    pressure_to_relative_altitude
)
from realistic_calibration import estimate_accelerometer_bias


# ==================================================
# 1. CONFIGURATION
# ==================================================

DT = 0.01
G = 9.81

CALIBRATION_SAMPLES = 1000
SIMULATION_SAMPLES = 1000

P_REF = 101325.0

ACCEL_NOISE_STD = 0.10

PRESSURE_NOISE_LEVELS = [2.5, 5.0, 10.0, 20.0]
SEEDS = range(101, 111)


# ==================================================
# 2. ONE SIMULATION TRIAL
# ==================================================

def run_trial(seed, pressure_noise_std):

    rng = np.random.default_rng(seed)

    # Stationary calibration
    true_accel_bias = 0.15

    calibration_accel = (
        G + true_accel_bias
        + rng.normal(0, ACCEL_NOISE_STD, CALIBRATION_SAMPLES)
    )

    calibration_pressure = (
        P_REF
        + rng.normal(0, pressure_noise_std, CALIBRATION_SAMPLES)
    )

    estimated_accel_bias = estimate_accelerometer_bias(
        calibration_accel, G
    )

    estimated_reference_pressure = np.mean(calibration_pressure)

    # Synthetic trajectory
    time = np.arange(SIMULATION_SAMPLES) * DT

    true_altitude = np.zeros(SIMULATION_SAMPLES)
    true_velocity = np.zeros(SIMULATION_SAMPLES)
    true_specific_force = np.zeros(SIMULATION_SAMPLES)

    altitude = 0.0
    velocity = 0.0
    landed = False

    for i, t in enumerate(time):

        if landed:
            specific_force = G
        elif t < 1.0:
            specific_force = G
        elif t < 5.0:
            specific_force = 15.0
        else:
            specific_force = 0.0

        true_altitude[i] = altitude
        true_velocity[i] = velocity
        true_specific_force[i] = specific_force

        acceleration = specific_force - G

        next_altitude = (
            altitude
            + velocity * DT
            + 0.5 * acceleration * DT**2
        )

        next_velocity = velocity + acceleration * DT

        if not landed and t >= 5.0 and next_altitude <= 0:
            next_altitude = 0.0
            next_velocity = 0.0
            landed = True

        altitude = next_altitude
        velocity = next_velocity

    # Sensor measurements
    measured_accel = (
        true_specific_force
        + true_accel_bias
        + rng.normal(0, ACCEL_NOISE_STD, SIMULATION_SAMPLES)
    )

    ideal_pressure = altitude_to_pressure(
        true_altitude, P_REF
    )

    measured_pressure = (
        ideal_pressure
        + rng.normal(0, pressure_noise_std, SIMULATION_SAMPLES)
    )

    # Calibration and pressure conversion
    calibrated_accel = measured_accel - estimated_accel_bias

    pressure_altitude = pressure_to_relative_altitude(
        measured_pressure,
        estimated_reference_pressure
    )

    # Pressure uncertainty propagated into altitude uncertainty
    sensitivity = 44330.0 * 0.190294957 / P_REF

    pressure_variance = pressure_noise_std**2 * (
        1.0 + 1.0 / CALIBRATION_SAMPLES
    )

    measurement_variance = sensitivity**2 * pressure_variance

    # Three-state Kalman filter
    kf = KalmanFilterBias1D(
        dt=DT,
        acceleration_noise=0.5,
        bias_noise=0.003,
        measurement_noise=measurement_variance
    )

    kf.x = np.array([
        [pressure_altitude[0]],
        [0.0],
        [0.0]
    ])

    kf.P = np.diag([
        measurement_variance,
        1.0,
        0.5**2
    ])

    estimated_altitude = np.zeros(SIMULATION_SAMPLES)
    estimated_velocity = np.zeros(SIMULATION_SAMPLES)

    estimated_altitude[0] = pressure_altitude[0]

    for i in range(1, SIMULATION_SAMPLES):

        kf.predict(
            calibrated_accel[i - 1],
            gravity=G
        )

        kf.update(pressure_altitude[i])

        state = kf.get_state()

        estimated_altitude[i] = state[0]
        estimated_velocity[i] = state[1]

    # Performance metrics
    pressure_rmse = np.sqrt(
        np.mean((pressure_altitude - true_altitude)**2)
    )

    altitude_rmse = np.sqrt(
        np.mean((estimated_altitude - true_altitude)**2)
    )

    velocity_rmse = np.sqrt(
        np.mean((estimated_velocity - true_velocity)**2)
    )

    improvement = (
        (pressure_rmse - altitude_rmse)
        / pressure_rmse
        * 100
    )

    return pressure_rmse, altitude_rmse, velocity_rmse, improvement


# ==================================================
# 3. RUN SENSITIVITY EXPERIMENT
# ==================================================

print("\nORION - PRESSURE NOISE SENSITIVITY TEST")
print("---------------------------------------")

print(f"Trials per noise level: {len(SEEDS)}")

all_results = {}

for noise_level in PRESSURE_NOISE_LEVELS:

    results = [
        run_trial(seed, noise_level)
        for seed in SEEDS
    ]

    results = np.array(results)

    all_results[noise_level] = results

    pressure_mean = np.mean(results[:, 0])
    altitude_mean = np.mean(results[:, 1])
    velocity_mean = np.mean(results[:, 2])
    improvement_mean = np.mean(results[:, 3])

    print(f"\nPRESSURE NOISE: {noise_level:.1f} Pa")

    print(f"Pressure-only RMSE: {pressure_mean:.4f} m")
    print(f"Kalman altitude RMSE: {altitude_mean:.4f} m")
    print(f"Kalman velocity RMSE: {velocity_mean:.4f} m/s")
    print(f"Mean altitude improvement: {improvement_mean:.2f}%")

    print(
        f"Altitude RMSE standard deviation: "
        f"{np.std(results[:, 1]):.4f} m"
    )


# ==================================================
# 4. FINAL COMPARISON
# ==================================================

print("\nSENSITIVITY SUMMARY")
print("-------------------")

print(
    f"{'Noise (Pa)':<15}"
    f"{'Pressure RMSE':<18}"
    f"{'Kalman RMSE':<16}"
    f"{'Velocity RMSE':<17}"
    f"{'Improvement':<12}"
)

for noise_level, results in all_results.items():

    print(
        f"{noise_level:<15.1f}"
        f"{np.mean(results[:, 0]):<18.4f}"
        f"{np.mean(results[:, 1]):<16.4f}"
        f"{np.mean(results[:, 2]):<17.4f}"
        f"{np.mean(results[:, 3]):.2f}%"
    )


# ==================================================
# 5. VISUALIZATION
# ==================================================

import matplotlib.pyplot as plt

noise_levels = np.array(PRESSURE_NOISE_LEVELS)

altitude_means = [
    np.mean(all_results[level][:, 1])
    for level in PRESSURE_NOISE_LEVELS
]

altitude_stds = [
    np.std(all_results[level][:, 1])
    for level in PRESSURE_NOISE_LEVELS
]

pressure_means = [
    np.mean(all_results[level][:, 0])
    for level in PRESSURE_NOISE_LEVELS
]

plt.figure(figsize=(10, 6))

plt.errorbar(
    noise_levels,
    altitude_means,
    yerr=altitude_stds,
    marker="o",
    capsize=5,
    label="Kalman altitude RMSE"
)

plt.plot(
    noise_levels,
    pressure_means,
    marker="s",
    label="Pressure-only altitude RMSE"
)

plt.xlabel("Pressure noise standard deviation (Pa)")
plt.ylabel("Altitude RMSE (m)")
plt.title("ORION - Pressure Noise Sensitivity")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()

plt.show()
