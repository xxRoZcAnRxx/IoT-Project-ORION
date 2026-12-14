
import numpy as np


class KalmanFilter1D:

    def __init__(self, dt, process_noise, measurement_noise):

        self.dt = dt

        # State: [altitude, velocity]
        self.x = np.zeros((2, 1))

        # State transition matrix
        self.F = np.array([
            [1, dt],
            [0, 1]
        ])

        # Acceleration input matrix
        self.B = np.array([
            [0.5 * dt**2],
            [dt]
        ])

        # Barometer observation matrix
        self.H = np.array([
            [1, 0]
        ])

        # Process noise covariance
        self.Q = process_noise * np.array([
        [dt**4 / 4, dt**3 / 2],
        [dt**3 / 2, dt**2]
        ])

        # Barometer measurement noise covariance
        self.R = np.array([[measurement_noise]])

        # Initial estimation covariance
        self.P = np.eye(2) * 10

    def predict(self, acceleration):

        # Predict state
        self.x = self.F @ self.x + self.B * acceleration

        # Predict covariance
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, barometer_altitude):

        # Measurement residual
        z = np.array([[barometer_altitude]])

        y = z - self.H @ self.x

        # Innovation covariance
        S = self.H @ self.P @ self.H.T + self.R

        # Kalman gain
        K = self.P @ self.H.T @ np.linalg.inv(S)

        # Correct state
        self.x = self.x + K @ y

        # Correct covariance
        I = np.eye(2)
        A = I - K @ self.H

        self.P = A @ self.P @ A.T + K @ self.R @ K.T

    def get_state(self):

        return self.x.flatten()
