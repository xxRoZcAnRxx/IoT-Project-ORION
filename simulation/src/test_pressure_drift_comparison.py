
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
from kalman_filter_pressure_bias import KalmanFilterPressureBias1D


# --------------------------------------------------
# CONFIGURATION
# --------------------------------------------------

DT = 0.01
GRAVITY = 9.81

DURATION = 10.0
CALIBRATION_DURATION = 10.0

ACCEL_NOISE_STD = 0.10
PRESSURE_NOISE_STD = 5.0

DRIFT_LEVELS = [0.0, 5.0, 10.0, 20.0]
SEEDS = range(101, 111)

REFERENCE_PRESSURE = 101325.0

ACCELERATION_NOISE = 0.5
ACCEL_BIAS_NOISE = 0.003

# Equivalent altitude metres / sqrt(second)
PRESSURE_BIAS_NOISE = 0.5


# --------------------------------------------------
# TRAJECTORY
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

        if altitude[i] < 0.0:
            altitude[i] = 0.0
            velocity[i] = 0.0
            specific_force[i] = GRAVITY

    return altitude, velocity, specific_force


# --------------------------------------------------
# ONE TRIAL
# --------------------------------------------------

def run_trial(seed, maximum_drift):

    rng = np.random.default_rng(seed)

    time = np.arange(0.0, DURATION, DT)

    calibration_samples = int(CALIBRATION_DURATION / DT)

    # 1. Stationary calibration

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

    # 2. True trajectory

    true_altitude, true_velocity, true_specific_force = (
        simulate_trajectory(time)
    )

    # 3. Synthetic accelerometer measurements

    measured_acceleration = (
        true_specific_force
        + 0.15
        + rng.normal(0.0, ACCEL_NOISE_STD, len(time))
    )

    calibrated_acceleration = (
        measured_acceleration - estimated_accel_bias
    )

    # 4. Synthetic pressure measurements

    true_pressure = altitude_to_pressure(
        true_altitude,
        REFERENCE_PRESSURE
    )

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

    pressure_altitude = pressure_to_relative_altitude(
        measured_pressure,
        estimated_reference_pressure
    )

    # 5. Measurement noise variance

    altitude_sensitivity = (
        44330.0
        * 0.190294957
        / estimated_reference_pressure
    )

    measurement_variance = (
        altitude_sensitivity**2
        * PRESSURE_NOISE_STD**2
        * (1.0 + 1.0 / calibration_samples)
    )

    # --------------------------------------------------
    # 6. THREE-STATE FILTER
    # --------------------------------------------------

    old_filter = KalmanFilterBias1D(
        dt=DT,
        acceleration_noise=ACCELERATION_NOISE,
        bias_noise=ACCEL_BIAS_NOISE,
        measurement_noise=measurement_variance
    )

    old_filter.x = np.array([
        [pressure_altitude[0]],
        [0.0],
        [0.0]
    ])

    old_filter.P = np.diag([
        measurement_variance,
        1.0,
        0.5**2
    ])

    # --------------------------------------------------
    # 7. FOUR-STATE FILTER
    # --------------------------------------------------

    new_filter = KalmanFilterPressureBias1D(
        dt=DT,
        acceleration_noise=ACCELERATION_NOISE,
        accelerometer_bias_noise=ACCEL_BIAS_NOISE,
        pressure_bias_noise=PRESSURE_BIAS_NOISE,
        measurement_noise=measurement_variance
    )

    # Known stationary ground reference at t = 0.
    # This provides an initial altitude constraint.

    new_filter.x = np.zeros((4, 1))

    new_filter.P = np.diag([
        0.05**2,
        1.0,
        0.5**2,
        0.5**2
    ])

    # --------------------------------------------------
    # 8. RUN BOTH FILTERS
    # --------------------------------------------------

    old_altitude = np.zeros(len(time))
    old_velocity = np.zeros(len(time))

    new_altitude = np.zeros(len(time))
    new_velocity = np.zeros(len(time))
    estimated_pressure_bias = np.zeros(len(time))

    old_altitude[0] = pressure_altitude[0]

    # Four-state filter starts from known ground altitude.
    new_altitude[0] = 0.0
    estimated_pressure_bias[0] = 0.0

    for i in range(1, len(time)):

        acceleration_input = calibrated_acceleration[i - 1]

        # Three-state filter

        old_filter.predict(
            acceleration_input,
            gravity=GRAVITY
        )

        old_filter.update(pressure_altitude[i])

        old_state = old_filter.get_state()

        old_altitude[i] = old_state[0]
        old_velocity[i] = old_state[1]

        # Four-state filter

        new_filter.predict(
            acceleration_input,
            gravity=GRAVITY
        )

        new_filter.update(pressure_altitude[i])

        new_state = new_filter.get_state()

        new_altitude[i] = new_state[0]
        new_velocity[i] = new_state[1]
        estimated_pressure_bias[i] = new_state[3]

    # --------------------------------------------------
    # 9. METRICS
    # --------------------------------------------------

    pressure_rmse = np.sqrt(
        np.mean((pressure_altitude - true_altitude)**2)
    )

    old_rmse = np.sqrt(
        np.mean((old_altitude - true_altitude)**2)
    )

    new_rmse = np.sqrt(
        np.mean((new_altitude - true_altitude)**2)
    )

    old_velocity_rmse = np.sqrt(
        np.mean((old_velocity - true_velocity)**2)
    )

    new_velocity_rmse = np.sqrt(
        np.mean((new_velocity - true_velocity)**2)
    )

    return {
        "pressure_rmse": pressure_rmse,
        "old_rmse": old_rmse,
        "new_rmse": new_rmse,
        "old_velocity_rmse": old_velocity_rmse,
        "new_velocity_rmse": new_velocity_rmse,
        "time": time,
        "true_altitude": true_altitude,
        "pressure_altitude": pressure_altitude,
        "old_altitude": old_altitude,
        "new_altitude": new_altitude,
        "pressure_drift": pressure_drift,
        "true_pressure": true_pressure,
        "estimated_pressure_bias": estimated_pressure_bias
    }


# --------------------------------------------------
# 10. MONTE CARLO COMPARISON
# --------------------------------------------------

print("\nORION - THREE-STATE VS FOUR-STATE KALMAN")
print("----------------------------------------")

print(f"Trials per drift level: {len(SEEDS)}")
print(f"Pressure bias noise: {PRESSURE_BIAS_NOISE:.3f} m/sqrt(s)")
print("Four-state initialization: known ground altitude = 0 m")

summary = {}

for drift in DRIFT_LEVELS:

    trials = [
        run_trial(seed, drift)
        for seed in SEEDS
    ]

    pressure_values = np.array([
        t["pressure_rmse"] for t in trials
    ])

    old_values = np.array([
        t["old_rmse"] for t in trials
    ])

    new_values = np.array([
        t["new_rmse"] for t in trials
    ])

    old_velocity_values = np.array([
        t["old_velocity_rmse"] for t in trials
    ])

    new_velocity_values = np.array([
        t["new_velocity_rmse"] for t in trials
    ])

    summary[drift] = {
        "pressure": np.mean(pressure_values),
        "old": np.mean(old_values),
        "new": np.mean(new_values),
        "old_velocity": np.mean(old_velocity_values),
        "new_velocity": np.mean(new_velocity_values),
        "old_std": np.std(old_values),
        "new_std": np.std(new_values)
    }

    print(f"\nMAXIMUM PRESSURE DRIFT: {drift:.1f} Pa")
    print(f"Pressure-only RMSE: {np.mean(pressure_values):.4f} m")
    print(f"Three-state Kalman RMSE: {np.mean(old_values):.4f} m")
    print(f"Four-state Kalman RMSE: {np.mean(new_values):.4f} m")

    print(
        f"Three-state velocity RMSE: "
        f"{np.mean(old_velocity_values):.4f} m/s"
    )

    print(
        f"Four-state velocity RMSE: "
        f"{np.mean(new_velocity_values):.4f} m/s"
    )

    print(
        f"Four-state altitude RMSE std: "
        f"{np.std(new_values):.4f} m"
    )


# --------------------------------------------------
# 11. SUMMARY TABLE
# --------------------------------------------------

print("\nCOMPARISON SUMMARY")
print("------------------")

print(
    f"{'Drift':<10}"
    f"{'Pressure':<14}"
    f"{'3-state':<14}"
    f"{'4-state':<14}"
    f"{'3-state vel.':<15}"
    f"{'4-state vel.':<15}"
)

for drift, values in summary.items():

    print(
        f"{drift:<10.1f}"
        f"{values['pressure']:<14.4f}"
        f"{values['old']:<14.4f}"
        f"{values['new']:<14.4f}"
        f"{values['old_velocity']:<15.4f}"
        f"{values['new_velocity']:<15.4f}"
    )


# --------------------------------------------------
# 12. DIAGNOSTIC TRIAL AT 20 Pa
# --------------------------------------------------

example = run_trial(seed=101, maximum_drift=20.0)

# Calculate the actual altitude error caused by injected
# pressure drift at each point of the trajectory.

biased_pressure_altitude = pressure_to_relative_altitude(
    example["true_pressure"] + example["pressure_drift"],
    REFERENCE_PRESSURE
)

unbiased_pressure_altitude = pressure_to_relative_altitude(
    example["true_pressure"],
    REFERENCE_PRESSURE
)

true_pressure_bias = (
    biased_pressure_altitude - unbiased_pressure_altitude
)

estimated_bias = example["estimated_pressure_bias"]

bias_rmse = np.sqrt(
    np.mean((estimated_bias - true_pressure_bias)**2)
)

print("\nPRESSURE BIAS ESTIMATION DIAGNOSTIC")
print("----------------------------------")

print(
    f"True final equivalent altitude bias: "
    f"{true_pressure_bias[-1]:.4f} m"
)

print(
    f"Estimated final pressure bias: "
    f"{estimated_bias[-1]:.4f} m"
)

print(f"Bias estimation RMSE: {bias_rmse:.4f} m")


# --------------------------------------------------
# 13. VISUALIZATION: RMSE COMPARISON
# --------------------------------------------------

drifts = list(summary.keys())

pressure_rmse = [summary[d]["pressure"] for d in drifts]
old_rmse = [summary[d]["old"] for d in drifts]
new_rmse = [summary[d]["new"] for d in drifts]

plt.figure(figsize=(9, 5))

plt.plot(
    drifts,
    pressure_rmse,
    marker="o",
    label="Pressure only"
)

plt.plot(
    drifts,
    old_rmse,
    marker="o",
    label="Three-state Kalman"
)

plt.errorbar(
    drifts,
    new_rmse,
    yerr=[summary[d]["new_std"] for d in drifts],
    marker="o",
    capsize=4,
    label="Four-state Kalman"
)

plt.xlabel("Maximum pressure drift (Pa)")
plt.ylabel("Mean altitude RMSE (m)")
plt.title("ORION - Kalman Filter Comparison")
plt.grid(True)
plt.legend()
plt.tight_layout()


# --------------------------------------------------
# 14. VISUALIZATION: PRESSURE BIAS ESTIMATION
# --------------------------------------------------

plt.figure(figsize=(10, 5))

plt.plot(
    example["time"],
    true_pressure_bias,
    label="True equivalent pressure bias"
)

plt.plot(
    example["time"],
    estimated_bias,
    label="Estimated pressure bias"
)

plt.xlabel("Time (s)")
plt.ylabel("Equivalent altitude bias (m)")
plt.title("ORION - Pressure Bias Estimation Diagnostic")
plt.grid(True)
plt.legend()
plt.tight_layout()


# --------------------------------------------------
# 15. VISUALIZATION: ALTITUDE ESTIMATION
# --------------------------------------------------

plt.figure(figsize=(10, 5))

plt.plot(
    example["time"],
    example["true_altitude"],
    label="True altitude"
)

plt.plot(
    example["time"],
    example["pressure_altitude"],
    alpha=0.7,
    label="Pressure altitude"
)

plt.plot(
    example["time"],
    example["old_altitude"],
    label="Three-state Kalman"
)

plt.plot(
    example["time"],
    example["new_altitude"],
    label="Four-state Kalman"
)

plt.xlabel("Time (s)")
plt.ylabel("Altitude (m)")
plt.title("ORION - Altitude Estimation at 20 Pa Drift")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.show()
