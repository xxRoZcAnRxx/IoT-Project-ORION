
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
GRAVITY = 9.81

CALIBRATION_DURATION = 10.0
SIMULATION_DURATION = 10.0

CALIBRATION_SAMPLES = int(CALIBRATION_DURATION / DT)
SIMULATION_SAMPLES = int(SIMULATION_DURATION / DT)

REFERENCE_PRESSURE = 101325.0

ACCELERATION_NOISE_STD = 0.10
PRESSURE_NOISE_STD = 5.0

SEEDS = range(101, 111)


# ==================================================
# 2. ONE COMPLETE SIMULATION TRIAL
# ==================================================

def run_trial(seed):

    rng = np.random.default_rng(seed)

    # ----------------------------------------------
    # Stationary calibration
    # ----------------------------------------------

    true_accelerometer_bias = 0.15

    calibration_acceleration = (
        GRAVITY
        + true_accelerometer_bias
        + rng.normal(
            0,
            ACCELERATION_NOISE_STD,
            CALIBRATION_SAMPLES
        )
    )

    calibration_pressure = (
        REFERENCE_PRESSURE
        + rng.normal(
            0,
            PRESSURE_NOISE_STD,
            CALIBRATION_SAMPLES
        )
    )

    estimated_accelerometer_bias = (
        estimate_accelerometer_bias(
            calibration_acceleration,
            GRAVITY
        )
    )

    estimated_reference_pressure = np.mean(
        calibration_pressure
    )

    # ----------------------------------------------
    # Synthetic trajectory
    # ----------------------------------------------

    time = np.arange(SIMULATION_SAMPLES) * DT

    true_altitude = np.zeros(SIMULATION_SAMPLES)
    true_velocity = np.zeros(SIMULATION_SAMPLES)
    true_specific_force = np.zeros(SIMULATION_SAMPLES)

    altitude = 0.0
    velocity = 0.0
    landed = False

    for i, t in enumerate(time):

        if landed:
            specific_force = GRAVITY
        elif t < 1.0:
            specific_force = GRAVITY
        elif t < 5.0:
            specific_force = 15.0
        else:
            specific_force = 0.0

        true_altitude[i] = altitude
        true_velocity[i] = velocity
        true_specific_force[i] = specific_force

        acceleration = specific_force - GRAVITY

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

    # ----------------------------------------------
    # Simulated sensor measurements
    # ----------------------------------------------

    measured_acceleration = (
        true_specific_force
        + true_accelerometer_bias
        + rng.normal(
            0,
            ACCELERATION_NOISE_STD,
            SIMULATION_SAMPLES
        )
    )

    ideal_pressure = altitude_to_pressure(
        true_altitude,
        REFERENCE_PRESSURE
    )

    measured_pressure = (
        ideal_pressure
        + rng.normal(
            0,
            PRESSURE_NOISE_STD,
            SIMULATION_SAMPLES
        )
    )

    # ----------------------------------------------
    # Sensor calibration
    # ----------------------------------------------

    calibrated_acceleration = (
        measured_acceleration
        - estimated_accelerometer_bias
    )

    pressure_altitude = pressure_to_relative_altitude(
        measured_pressure,
        estimated_reference_pressure
    )

    # ----------------------------------------------
    # Pressure measurement uncertainty
    # ----------------------------------------------

    altitude_sensitivity = (
        44330.0 * 0.190294957 / REFERENCE_PRESSURE
    )

    effective_pressure_variance = (
        PRESSURE_NOISE_STD**2
        * (1.0 + 1.0 / CALIBRATION_SAMPLES)
    )

    measurement_variance = (
        altitude_sensitivity**2
        * effective_pressure_variance
    )

    # ----------------------------------------------
    # Three-state Kalman filter
    # ----------------------------------------------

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
    estimated_bias = np.zeros(SIMULATION_SAMPLES)

    estimated_altitude[0] = pressure_altitude[0]

    for i in range(1, SIMULATION_SAMPLES):

        kf.predict(
            calibrated_acceleration[i - 1],
            gravity=GRAVITY
        )

        kf.update(pressure_altitude[i])

        state = kf.get_state()

        estimated_altitude[i] = state[0]
        estimated_velocity[i] = state[1]
        estimated_bias[i] = state[2]

    # ----------------------------------------------
    # Performance metrics
    # ----------------------------------------------

    pressure_rmse = np.sqrt(
        np.mean(
            (pressure_altitude - true_altitude)**2
        )
    )

    altitude_rmse = np.sqrt(
        np.mean(
            (estimated_altitude - true_altitude)**2
        )
    )

    velocity_rmse = np.sqrt(
        np.mean(
            (estimated_velocity - true_velocity)**2
        )
    )

    true_residual_bias = (
        true_accelerometer_bias
        - estimated_accelerometer_bias
    )

    bias_error = (
        estimated_bias[-1] - true_residual_bias
    )

    calibration_error = (
        estimated_accelerometer_bias
        - true_accelerometer_bias
    )

    improvement = (
        (pressure_rmse - altitude_rmse)
        / pressure_rmse
        * 100
    )

    return {
        "seed": seed,
        "pressure_rmse": pressure_rmse,
        "altitude_rmse": altitude_rmse,
        "velocity_rmse": velocity_rmse,
        "bias_error": bias_error,
        "calibration_error": calibration_error,
        "improvement": improvement
    }


# ==================================================
# 3. RUN MONTE CARLO EXPERIMENT
# ==================================================

results = [
    run_trial(seed)
    for seed in SEEDS
]


# ==================================================
# 4. DISPLAY INDIVIDUAL RESULTS
# ==================================================

print("\nORION - MONTE CARLO VALIDATION")
print("--------------------------------")

print(f"Number of trials: {len(results)}")
print(f"Seeds: {SEEDS.start} to {SEEDS.stop - 1}")

print("\nINDIVIDUAL TRIAL RESULTS")

print(
    f"{'Seed':<8}"
    f"{'Pressure RMSE':<17}"
    f"{'Kalman RMSE':<16}"
    f"{'Velocity RMSE':<17}"
    f"{'Improvement':<14}"
)

for result in results:

    print(
        f"{result['seed']:<8}"
        f"{result['pressure_rmse']:<17.4f}"
        f"{result['altitude_rmse']:<16.4f}"
        f"{result['velocity_rmse']:<17.4f}"
        f"{result['improvement']:<14.2f}%"
    )


# ==================================================
# 5. STATISTICAL SUMMARY
# ==================================================

def summarize(key):

    values = np.array([
        result[key]
        for result in results
    ])

    return (
        np.mean(values),
        np.std(values),
        np.min(values),
        np.max(values)
    )


print("\nSTATISTICAL SUMMARY")
print("(Mean, population standard deviation, minimum, maximum)")

metrics = [
    ("Pressure altitude RMSE", "pressure_rmse", "m"),
    ("Kalman altitude RMSE", "altitude_rmse", "m"),
    ("Kalman velocity RMSE", "velocity_rmse", "m/s"),
    ("Accelerometer calibration error", "calibration_error", "m/s²"),
    ("Final bias estimation error", "bias_error", "m/s²"),
    ("Altitude improvement", "improvement", "%")
]

for label, key, unit in metrics:

    mean, std, minimum, maximum = summarize(key)

    print(f"\n{label} ({unit})")
    print(f"Mean:   {mean:.4f}")
    print(f"Std:    {std:.4f}")
    print(f"Min:    {minimum:.4f}")
    print(f"Max:    {maximum:.4f}")


# ==================================================
# 6. VALIDATION CHECK
# ==================================================

altitude_values = np.array([
    result["altitude_rmse"]
    for result in results
])

pressure_values = np.array([
    result["pressure_rmse"]
    for result in results
])

velocity_values = np.array([
    result["velocity_rmse"]
    for result in results
])

print("\nVALIDATION CHECK")

print(
    "Kalman improved altitude in every trial:",
    np.all(altitude_values < pressure_values)
)

print(
    "All altitude RMSE values finite:",
    np.all(np.isfinite(altitude_values))
)

print(
    "All velocity RMSE values finite:",
    np.all(np.isfinite(velocity_values))
)
