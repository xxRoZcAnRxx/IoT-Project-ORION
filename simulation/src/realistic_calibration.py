
import numpy as np


def estimate_accelerometer_bias(
    stationary_measurements,
    gravity=9.81
):
    estimated_gravity = np.mean(stationary_measurements)
    return estimated_gravity - gravity


def estimate_barometer_reference(
    stationary_altitude_measurements
):
    return np.mean(stationary_altitude_measurements)


def convert_to_relative_altitude(
    measured_altitude,
    reference_altitude
):
    return measured_altitude - reference_altitude


if __name__ == "__main__":

    rng = np.random.default_rng(42)

    gravity = 9.81
    true_bias = 0.15

    # Simulated stationary measurements
    accelerometer_samples = (
        gravity
        + true_bias
        + rng.normal(0, 0.10, 1000)
    )

    barometer_samples = (
        100.0
        + 1.5
        + rng.normal(0, 0.8, 1000)
    )

    # Accelerometer calibration
    estimated_bias = estimate_accelerometer_bias(
        accelerometer_samples,
        gravity
    )

    # Barometer calibration
    estimated_reference = estimate_barometer_reference(
        barometer_samples
    )

    # Relative altitude
    relative_altitude = convert_to_relative_altitude(
        barometer_samples,
        estimated_reference
    )

    print("ORION - STATIONARY CALIBRATION")
    print("------------------------------")

    print(f"True accelerometer bias: {true_bias:.4f} m/s²")
    print(f"Estimated bias: {estimated_bias:.4f} m/s²")

    print(
        f"Bias estimation error: "
        f"{abs(estimated_bias - true_bias):.4f} m/s²"
    )

    print(f"\nTrue barometer altitude: 100.0000 m")

    print(
        f"Estimated barometer reference: "
        f"{estimated_reference:.4f} m"
    )

    print("\nRELATIVE ALTITUDE CALIBRATION")
    print("-----------------------------")

    print(
        f"Initial relative altitude: "
        f"{relative_altitude[0]:.4f} m"
    )

    print(
        f"Mean relative altitude: "
        f"{np.mean(relative_altitude):.4f} m"
    )

    print(
        f"Relative altitude standard deviation: "
        f"{np.std(relative_altitude):.4f} m"
    )

