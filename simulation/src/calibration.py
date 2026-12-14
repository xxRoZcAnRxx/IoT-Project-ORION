import numpy as np

def estimate_bias(measured, reference):
    error = measured - reference
    return np.mean(error)

def calibrate(measured, estimated_bias):
    return measured - estimated_bias