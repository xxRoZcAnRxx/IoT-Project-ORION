
import numpy as np


def simulate_accelerometer(
    ideal_specific_force,
    bias=0.15,
    noise_std=0.10,
    seed=42
):
    """
    Generate artificial accelerometer measurements.

    ideal_specific_force: ideal specific force (m/s²)
    bias: constant sensor bias (m/s²)
    noise_std: Gaussian noise standard deviation (m/s²)
    """

    rng = np.random.default_rng(seed)

    noise = rng.normal(
        loc=0.0,
        scale=noise_std,
        size=len(ideal_specific_force)
    )

    measured = ideal_specific_force + bias + noise

    return measured


def simulate_barometer(
    ideal_altitude,
    bias=1.5,
    noise_std=0.8,
    seed=43
):
    """
    Generate artificial barometric altitude measurements.

    ideal_altitude: ideal altitude (m)
    bias: constant altitude offset (m)
    noise_std: Gaussian noise standard deviation (m)
    """

    rng = np.random.default_rng(seed)

    noise = rng.normal(
        loc=0.0,
        scale=noise_std,
        size=len(ideal_altitude)
    )

    measured = ideal_altitude + bias + noise

    return measured
