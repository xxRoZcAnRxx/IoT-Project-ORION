
from calibration import calibrate
from filtering import moving_average

def process_sensor(measured, estimated_bias, window_size=10):
    # Step 1: Remove estimated bias
    calibrated = calibrate(measured, estimated_bias)

    # Step 2: Reduce random noise
    filtered = moving_average(calibrated, window_size)

    return calibrated, filtered