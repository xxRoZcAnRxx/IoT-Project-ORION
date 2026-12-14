
import numpy as np


class KalmanFilterBias1D:

    def __init__(
        self,
        dt,
        acceleration_noise=0.5,
        bias_noise=0.01,
        measurement_noise=0.8**2
    ):

        self.dt = dt

        # State: altitude, velocity, accelerometer bias
        self.x = np.zeros((3, 1))

        # State transition matrix
        self.F = np.array([
            [1, dt, -0.5 * dt**2],
            [0, 1, -dt],
            [0, 0, 1]
        ])

        # Acceleration input matrix
        self.B = np.array([
            [0.5 * dt**2],
            [dt],
            [0]
        ])

        # Barometer measures altitude only
        self.H = np.array([[1, 0, 0]])

        # Process noise covariance
        q = acceleration_noise**2

        self.Q = q * np.array([
            [dt**4 / 4, dt**3 / 2, 0],
            [dt**3 / 2, dt**2, 0],
            [0, 0, 0]
        ])

        # Accelerometer bias random-walk uncertainty
        self.Q[2, 2] = bias_noise**2 * dt

        # Barometer measurement noise
        self.R = np.array([[measurement_noise]])

        # Initial covariance
        self.P = np.diag([
            0.8**2,
            1.0,
            0.5**2
        ])

        self.I = np.eye(3)

    def predict(self, measured_specific_force, gravity=9.81):

        acceleration_input = measured_specific_force - gravity

        self.x = (
            self.F @ self.x
            + self.B * acceleration_input
        )

        self.P = (
            self.F @ self.P @ self.F.T
            + self.Q
        )

    def update(self, barometer_altitude):

        z = np.array([[barometer_altitude]])

        innovation = z - self.H @ self.x

        S = (
            self.H @ self.P @ self.H.T
            + self.R
        )

        K = (
            self.P @ self.H.T
            @ np.linalg.inv(S)
        )

        self.x = self.x + K @ innovation

        # Joseph covariance update
        A = self.I - K @ self.H

        self.P = (
            A @ self.P @ A.T
            + K @ self.R @ K.T
        )

    def get_state(self):
        return self.x.flatten()
