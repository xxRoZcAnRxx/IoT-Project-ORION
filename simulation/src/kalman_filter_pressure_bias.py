
import numpy as np


class KalmanFilterPressureBias1D:

    def __init__(
        self,
        dt,
        acceleration_noise=0.5,
        accelerometer_bias_noise=0.003,
        pressure_bias_noise=0.05,
        measurement_noise=0.8**2
    ):

        self.dt = dt

        # State: [altitude, velocity, accel_bias, pressure_bias]
        self.x = np.zeros((4, 1))

        self.F = np.array([
            [1, dt, -0.5 * dt**2, 0],
            [0, 1, -dt, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])

        self.B = np.array([
            [0.5 * dt**2],
            [dt],
            [0],
            [0]
        ])

        # Pressure altitude measurement:
        # z = altitude + pressure bias
        self.H = np.array([[1, 0, 0, 1]])

        # Process noise
        q_acc = acceleration_noise**2

        self.Q = np.zeros((4, 4))

        self.Q[:2, :2] = q_acc * np.array([
            [dt**4 / 4, dt**3 / 2],
            [dt**3 / 2, dt**2]
        ])

        self.Q[2, 2] = accelerometer_bias_noise**2 * dt
        self.Q[3, 3] = pressure_bias_noise**2 * dt

        self.R = np.array([[measurement_noise]])

        self.P = np.diag([
            0.8**2,
            1.0,
            0.5**2,
            0.5**2
        ])

        self.I = np.eye(4)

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

    def update(self, pressure_altitude):

        z = np.array([[pressure_altitude]])

        innovation = z - self.H @ self.x

        S = self.H @ self.P @ self.H.T + self.R

        K = self.P @ self.H.T @ np.linalg.inv(S)

        self.x = self.x + K @ innovation

        A = self.I - K @ self.H

        # Joseph covariance update
        self.P = (
            A @ self.P @ A.T
            + K @ self.R @ K.T
        )

    def get_state(self):

        return self.x.flatten()
