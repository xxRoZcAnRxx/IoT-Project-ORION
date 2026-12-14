import numpy as np

def moving_average(signal, window_size=10):
    left = (window_size - 1) // 2
    right = window_size // 2

    padded = np.pad(signal, (left, right), mode="edge")

    kernel = np.ones(window_size) / window_size

    return np.convolve(padded, kernel, mode="valid")