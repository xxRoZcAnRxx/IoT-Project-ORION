
import numpy as np

# Standard atmosphere approximation
REFERENCE_EXPONENT = 0.190294957
SCALE_HEIGHT = 44330.0

def altitude_to_pressure(
    relative_altitude,
    reference_pressure=101325.0
):
    """
    Convert relative altitude (m) into atmospheric pressure (Pa).

    Uses the standard-atmosphere approximation.
    """

    relative_altitude = np.asarray(relative_altitude)

    if np.any(relative_altitude >= SCALE_HEIGHT):
        raise ValueError("Altitude exceeds the model's valid range.")

    pressure = reference_pressure * (
        1.0 - relative_altitude / SCALE_HEIGHT
    ) ** (1.0 / REFERENCE_EXPONENT)

    return pressure

def pressure_to_relative_altitude(
    pressure,
    reference_pressure
):
    """
    Convert pressure measurements (Pa) into relative altitude (m).

    reference_pressure is the stationary calibration pressure.
    """

    pressure = np.asarray(pressure)

    if np.any(pressure <= 0) or reference_pressure <= 0:
        raise ValueError("Pressure must be positive.")

    relative_altitude = SCALE_HEIGHT * (
        1.0 - (pressure / reference_pressure) ** REFERENCE_EXPONENT
    )

    return relative_altitude

if __name__ == "__main__":

    print("ORION - BMP280 PRESSURE MODEL")
    print("-----------------------------")

    reference_pressure = 101325.0

    test_altitudes = np.array([
        0.0,
        10.0,
        50.0,
        100.0,
        500.0,
        1000.0
    ])

    pressures = altitude_to_pressure(
        test_altitudes,
        reference_pressure
    )

    recovered_altitudes = pressure_to_relative_altitude(
        pressures,
        reference_pressure
    )

    print("\nPRESSURE CONVERSION TEST")

    print(
        f"{'True altitude (m)':<22}"
        f"{'Pressure (Pa)':<20}"
        f"{'Recovered altitude (m)':<24}"
    )

    for h, p, recovered in zip(
        test_altitudes,
        pressures,
        recovered_altitudes
    ):

        print(
            f"{h:<22.2f}"
            f"{p:<20.2f}"
            f"{recovered:<24.4f}"
        )

    conversion_error = np.max(
        np.abs(recovered_altitudes - test_altitudes)
    )

    print(f"\nMaximum conversion error: {conversion_error:.8f} m")