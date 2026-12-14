
import numpy as np
import matplotlib.pyplot as plt

from pressure_model import (
    altitude_to_pressure,
    pressure_to_relative_altitude
)
from realistic_calibration import (
    estimate_accelerometer_bias,
    estimate_barometer_reference
)
from kalman_filter_bias import KalmanFilterBias1D


# --------------------------------------------------
# CONFIGURATION
# --------------------------------------------------

DT = 0.01
GRAVITY = 9.81

DURATION = 10.0
CALIBRATION_DURATION = 10.0

ACCEL_NOISE_STD = 0.10
PRESSURE_NOISE_STD = 5.0

# Maximum pressure offset reached at the end
# of the simulated trajectory.
DRIFT_LEVELS = [0.0, 5.0, 10.0, 20.0]

SEEDS = range(101, 111)

REFERENCE_PRESSURE = 101325.0

ACCELERATION_NOISE = 0.5
BIAS_NOISE = 0.003


# --------------------------------------------------
# TRAJECTORY SIMULATION
# --------------------------------------------------

def simulate_trajectory(time):
    n = len(time)

    altitude = np.zeros(n)
    velocity = np.zeros(n)
    specific_force = np.full(n, GRAVITY)

    for i in range(1, n):

        if time[i] < 1.0:
            specific_force[i] = GRAVITY

        elif time[i] < 5.0:
            specific_force[i] = 15.0

        else:
            specific_force[i] = 0.0

        acceleration = specific_force[i] - GRAVITY

        velocity[i] = velocity[i - 1] + acceleration * DT

        altitude[i] = (
            altitude[i - 1]
            + 0.5 * (velocity[i - 1] + velocity[i]) * DT
        )

        # Simplified ground-contact condition.
        if altitude[i] < 0.0:
            altitude[i] = 0.0
            velocity[i] = 0.0
            specific_force[i] = GRAVITY

    return altitude, velocity, specific_force


# --------------------------------------------------
# ONE MONTE CARLO TRIAL
# --------------------------------------------------

def run_trial(seed, maximum_drift):

    rng = np.random.default_rng(seed)

    time = np.arange(0.0, DURATION, DT)

    calibration_samples = int(CALIBRATION_DURATION / DT)

    # ----------------------------------------------
    # 1. STATIONARY CALIBRATION
    # ----------------------------------------------

    calibration_acceleration = (
        GRAVITY
        + 0.15
        + rng.normal(0.0, ACCEL_NOISE_STD, calibration_samples)
    )

    calibration_pressure = (
        REFERENCE_PRESSURE
        + rng.normal(0.0, PRESSURE_NOISE_STD, calibration_samples)
    )

    estimated_accel_bias = estimate_accelerometer_bias(
        calibration_acceleration,
        GRAVITY
    )

    estimated_reference_pressure = estimate_barometer_reference(
        calibration_pressure
    )

    # ----------------------------------------------
    # 2. TRUE TRAJECTORY
    # ----------------------------------------------

    true_altitude, true_velocity, true_specific_force = (
        simulate_trajectory(time)
    )

    # ----------------------------------------------
    # 3. SYNTHETIC SENSOR MEASUREMENTS
    # ----------------------------------------------

    measured_acceleration = (
        true_specific_force
        + 0.15
        + rng.normal(0.0, ACCEL_NOISE_STD, len(time))
    )

    calibrated_acceleration = (
        measured_acceleration - estimated_accel_bias
    )

    true_pressure = altitude_to_pressure(
        true_altitude,
        REFERENCE_PRESSURE
    )

    # Linear pressure drift from zero to maximum_drift.
    pressure_drift = np.linspace(
        0.0,
        maximum_drift,
        len(time)
    )

    measured_pressure = (
        true_pressure
        + pressure_drift
        + rng.normal(0.0, PRESSURE_NOISE_STD, len(time))
    )

    # ----------------------------------------------
    # 4. PRESSURE-TO-ALTITUDE CONVERSION
    # ----------------------------------------------

    pressure_altitude = pressure_to_relative_altitude(
        measured_pressure,
        estimated_reference_pressure
    )

    # ----------------------------------------------
    # 5. KALMAN FILTER
    # ----------------------------------------------

    altitude_sensitivity = (
        44330.0 * 0.190294957 / estimated_reference_pressure
    )

    altitude_measurement_variance = (
        altitude_sensitivity**2
        * PRESSURE_NOISE_STD**2
        * (1.0 + 1.0 / calibration_samples)
    )

    kf = KalmanFilterBias1D(
        dt=DT,
        acceleration_noise=ACCELERATION_NOISE,
        bias_noise=BIAS_NOISE,
        measurement_noise=altitude_measurement_variance
    )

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

    estimated_altitude = np.zeros(len(time))
    estimated_velocity = np.zeros(len(time))

    estimated_altitude[0] = pressure_altitude[0]

    for i in range(1, len(time)):

        kf.predict(
            calibrated_acceleration[i - 1],
            gravity=GRAVITY
        )

        kf.update(pressure_altitude[i])

        state = kf.get_state()

        estimated_altitude[i] = state[0]
        estimated_velocity[i] = state[1]

    # ----------------------------------------------
    # 6. PERFORMANCE METRICS
    # ----------------------------------------------

    pressure_rmse = np.sqrt(
        np.mean((pressure_altitude - true_altitude)**2)
    )

    kalman_rmse = np.sqrt(
        np.mean((estimated_altitude - true_altitude)**2)
    )

    velocity_rmse = np.sqrt(
        np.mean((estimated_velocity - true_velocity)**2)
    )

    improvement = (
        (pressure_rmse - kalman_rmse)
        / pressure_rmse
        * 100.0
    )

    return {
        "pressure_rmse": pressure_rmse,
        "kalman_rmse": kalman_rmse,
        "velocity_rmse": velocity_rmse,
        "improvement": improvement,
        "time": time,
        "pressure_drift": pressure_drift,
        "true_altitude": true_altitude,
        "pressure_altitude": pressure_altitude,
        "estimated_altitude": estimated_altitude
    }


# --------------------------------------------------
# MONTE CARLO SENSITIVITY TEST
# --------------------------------------------------

print("\nORION - PRESSURE DRIFT SENSITIVITY TEST")
print("---------------------------------------")
print(f"Trials per drift level: {len(SEEDS)}")
print(f"Pressure noise std: {PRESSURE_NOISE_STD:.2f} Pa")

results = {}

for drift in DRIFT_LEVELS:

    trials = [
        run_trial(seed, drift)
        for seed in SEEDS
    ]

    pressure_errors = np.array([
        trial["pressure_rmse"] for trial in trials
    ])

    kalman_errors = np.array([
        trial["kalman_rmse"] for trial in trials
    ])

    velocity_errors = np.array([
        trial["velocity_rmse"] for trial in trials
    ])

    improvements = np.array([
        trial["improvement"] for trial in trials
    ])

    results[drift] = {
        "pressure_mean": np.mean(pressure_errors),
        "kalman_mean": np.mean(kalman_errors),
        "velocity_mean": np.mean(velocity_errors),
        "improvement_mean": np.mean(improvements),
        "kalman_std": np.std(kalman_errors)
    }

    print(f"\nMAXIMUM PRESSURE DRIFT: {drift:.1f} Pa")
    print(f"Pressure-only RMSE: {np.mean(pressure_errors):.4f} m")
    print(f"Kalman altitude RMSE: {np.mean(kalman_errors):.4f} m")
    print(f"Kalman velocity RMSE: {np.mean(velocity_errors):.4f} m/s")
    print(f"Mean altitude improvement: {np.mean(improvements):.2f}%")
    print(f"Altitude RMSE standard deviation: {np.std(kalman_errors):.4f} m")


# --------------------------------------------------
# SUMMARY
# --------------------------------------------------

print("\nPRESSURE DRIFT SUMMARY")
print("----------------------")

print(
    f"{'Drift (Pa)':<14}"
    f"{'Pressure RMSE':<18}"
    f"{'Kalman RMSE':<16}"
    f"{'Velocity RMSE':<17}"
    f"{'Improvement':<12}"
)

for drift, result in results.items():

    print(
        f"{drift:<14.1f}"
        f"{result['pressure_mean']:<18.4f}"
        f"{result['kalman_mean']:<16.4f}"
        f"{result['velocity_mean']:<17.4f}"
        f"{result['improvement_mean']:.2f}%"
    )


# --------------------------------------------------
# VISUALIZATION
# --------------------------------------------------

drift_values = list(results.keys())

pressure_means = [
    results[d]["pressure_mean"] for d in drift_values
]

kalman_means = [
    results[d]["kalman_mean"] for d in drift_values
]

kalman_stds = [
    results[d]["kalman_std"] for d in drift_values
]

plt.figure(figsize=(9, 5))

plt.plot(
    drift_values,
    pressure_means,
    marker="o",
    label="Pressure-only"
)

plt.errorbar(
    drift_values,
    kalman_means,
    yerr=kalman_stds,
    marker="o",
    capsize=4,
    label="Kalman filter"
)

plt.xlabel("Maximum pressure drift (Pa)")
plt.ylabel("Mean altitude RMSE (m)")
plt.title("ORION - Altitude Estimation Under Pressure Drift")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.figure(figsize=(9, 5))

example = run_trial(seed=101, maximum_drift=20.0)

plt.plot(
    example["time"],
    example["pressure_drift"],
    label="Injected pressure drift"
)

plt.xlabel("Time (s)")
plt.ylabel("Pressure offset (Pa)")
plt.title("ORION - Simulated Pressure Drift Profile")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.show()
