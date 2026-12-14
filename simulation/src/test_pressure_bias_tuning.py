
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

PRESSURE_BIAS_NOISE_LEVELS = [
    0.001, 0.003, 0.01, 0.03, 0.1, 0.5
]

SEEDS = range(101, 111)

REFERENCE_PRESSURE = 101325.0

ACCELERATION_NOISE = 0.5
ACCEL_BIAS_NOISE = 0.003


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

def run_trial(seed, maximum_drift, pressure_bias_noise):

    rng = np.random.default_rng(seed)

    time = np.arange(0.0, DURATION, DT)

    calibration_samples = int(
        CALIBRATION_DURATION / DT
    )

    # 1. Stationary calibration

    calibration_acceleration = (
        GRAVITY
        + 0.15
        + rng.normal(
            0.0,
            ACCEL_NOISE_STD,
            calibration_samples
        )
    )

    calibration_pressure = (
        REFERENCE_PRESSURE
        + rng.normal(
            0.0,
            PRESSURE_NOISE_STD,
            calibration_samples
        )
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

    # 3. Accelerometer measurements

    measured_acceleration = (
        true_specific_force
        + 0.15
        + rng.normal(
            0.0,
            ACCEL_NOISE_STD,
            len(time)
        )
    )

    calibrated_acceleration = (
        measured_acceleration - estimated_accel_bias
    )

    # 4. Pressure measurements and drift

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
        + rng.normal(
            0.0,
            PRESSURE_NOISE_STD,
            len(time)
        )
    )

    pressure_altitude = pressure_to_relative_altitude(
        measured_pressure,
        estimated_reference_pressure
    )

    # 5. Approximate altitude measurement variance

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

    # 6. Four-state Kalman filter

    kf = KalmanFilterPressureBias1D(
        dt=DT,
        acceleration_noise=ACCELERATION_NOISE,
        accelerometer_bias_noise=ACCEL_BIAS_NOISE,
        pressure_bias_noise=pressure_bias_noise,
        measurement_noise=measurement_variance
    )

    kf.x = np.array([
        [pressure_altitude[0]],
        [0.0],
        [0.0],
        [0.0]
    ])

    kf.P = np.diag([
        measurement_variance,
        1.0,
        0.5**2,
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

    # 7. Performance metrics

    pressure_rmse = np.sqrt(
        np.mean((pressure_altitude - true_altitude)**2)
    )

    kalman_rmse = np.sqrt(
        np.mean((estimated_altitude - true_altitude)**2)
    )

    velocity_rmse = np.sqrt(
        np.mean((estimated_velocity - true_velocity)**2)
    )

    return pressure_rmse, kalman_rmse, velocity_rmse


# --------------------------------------------------
# PARAMETER SWEEP
# --------------------------------------------------

print("\nORION - PRESSURE BIAS NOISE TUNING")
print("----------------------------------")

print(f"Trials per configuration: {len(SEEDS)}")
print(f"Pressure noise std: {PRESSURE_NOISE_STD:.2f} Pa")

results = {}

for bias_noise in PRESSURE_BIAS_NOISE_LEVELS:

    results[bias_noise] = {}

    print(
        f"\n===================================="
        f"\nPRESSURE BIAS NOISE: {bias_noise:.3f}"
        f"\n===================================="
    )

    for drift in DRIFT_LEVELS:

        trials = [
            run_trial(seed, drift, bias_noise)
            for seed in SEEDS
        ]

        pressure_values = np.array([
            trial[0] for trial in trials
        ])

        altitude_values = np.array([
            trial[1] for trial in trials
        ])

        velocity_values = np.array([
            trial[2] for trial in trials
        ])

        results[bias_noise][drift] = {
            "pressure_mean": np.mean(pressure_values),
            "altitude_mean": np.mean(altitude_values),
            "altitude_std": np.std(altitude_values),
            "velocity_mean": np.mean(velocity_values)
        }

        print(f"\nMaximum drift: {drift:.1f} Pa")

        print(
            f"Pressure-only RMSE: "
            f"{np.mean(pressure_values):.4f} m"
        )

        print(
            f"Four-state altitude RMSE: "
            f"{np.mean(altitude_values):.4f} m"
        )

        print(
            f"Altitude RMSE std: "
            f"{np.std(altitude_values):.4f} m"
        )

        print(
            f"Velocity RMSE: "
            f"{np.mean(velocity_values):.4f} m/s"
        )


# --------------------------------------------------
# COMPARISON TABLE
# --------------------------------------------------

print("\nALTITUDE RMSE COMPARISON")
print("------------------------")

header = f"{'Bias noise':<14}"

for drift in DRIFT_LEVELS:
    header += f"{drift:>12.1f} Pa"

print(header)

for bias_noise in PRESSURE_BIAS_NOISE_LEVELS:

    row = f"{bias_noise:<14.3f}"

    for drift in DRIFT_LEVELS:

        value = results[bias_noise][drift]["altitude_mean"]

        row += f"{value:>12.4f}"

    print(row)


# --------------------------------------------------
# BEST CONFIGURATION FOR EACH DRIFT
# --------------------------------------------------

print("\nBEST TESTED CONFIGURATION PER DRIFT")
print("-----------------------------------")

for drift in DRIFT_LEVELS:

    best_noise = min(
        PRESSURE_BIAS_NOISE_LEVELS,
        key=lambda value: results[value][drift]["altitude_mean"]
    )

    best_rmse = results[best_noise][drift]["altitude_mean"]

    print(
        f"{drift:5.1f} Pa drift -> "
        f"bias noise {best_noise:.3f}, "
        f"RMSE {best_rmse:.4f} m"
    )


# --------------------------------------------------
# VISUALIZATION
# --------------------------------------------------

plt.figure(figsize=(10, 6))

for drift in DRIFT_LEVELS:

    values = [
        results[noise][drift]["altitude_mean"]
        for noise in PRESSURE_BIAS_NOISE_LEVELS
    ]

    plt.plot(
        PRESSURE_BIAS_NOISE_LEVELS,
        values,
        marker="o",
        label=f"{drift:.0f} Pa drift"
    )

plt.xscale("log")
plt.xlabel("Pressure bias process noise (m/sqrt(s))")
plt.ylabel("Mean altitude RMSE (m)")
plt.title("ORION - Pressure Bias Noise Tuning")
plt.grid(True)
plt.legend()
plt.tight_layout()


plt.figure(figsize=(10, 6))

for drift in DRIFT_LEVELS:

    values = [
        results[noise][drift]["altitude_std"]
        for noise in PRESSURE_BIAS_NOISE_LEVELS
    ]

    plt.plot(
        PRESSURE_BIAS_NOISE_LEVELS,
        values,
        marker="o",
        label=f"{drift:.0f} Pa drift"
    )

plt.xscale("log")
plt.xlabel("Pressure bias process noise (m/sqrt(s))")
plt.ylabel("Altitude RMSE standard deviation (m)")
plt.title("ORION - Trial-to-Trial Variability")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.show()
