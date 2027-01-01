import math
from dataclasses import dataclass

import numpy as np
from swarm_common.angles import wrap_angle
from swarm_common.types import Pose2D


@dataclass(frozen=True)
class EkfNoise:
    linear_acceleration_std: float
    angular_acceleration_std: float
    encoder_linear_std: float
    encoder_angular_std: float
    imu_angular_std: float
    initial_position_std: float
    initial_yaw_std: float


def measured_velocity(previous, current, elapsed):
    distance = math.dist(previous.point, current.point)
    heading = previous.yaw + wrap_angle(current.yaw - previous.yaw) / 2.0
    forward = math.cos(heading) * (current.x - previous.x) + math.sin(heading) * (
        current.y - previous.y
    )
    linear = math.copysign(distance, forward) / elapsed
    return linear, wrap_angle(current.yaw - previous.yaw) / elapsed


class DifferentialDriveEkf:
    ENCODER_MODEL = np.array([[0.0, 0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 0.0, 1.0]])
    IMU_MODEL = np.array([[0.0, 0.0, 0.0, 0.0, 1.0]])

    def __init__(self, initial_pose, noise):
        self._noise = noise
        self.state = np.array([initial_pose.x, initial_pose.y, initial_pose.yaw, 0.0, 0.0])
        self.covariance = np.diag(
            [
                noise.initial_position_std**2,
                noise.initial_position_std**2,
                noise.initial_yaw_std**2,
                0.0,
                0.0,
            ]
        )

    @property
    def pose(self):
        return Pose2D(float(self.state[0]), float(self.state[1]), float(self.state[2]))

    @property
    def linear_velocity(self):
        return float(self.state[3])

    @property
    def angular_velocity(self):
        return float(self.state[4])

    def predict(self, dt):
        _, _, yaw, linear, angular = self.state
        cosine, sine = math.cos(yaw), math.sin(yaw)
        self.state[0] += linear * dt * cosine
        self.state[1] += linear * dt * sine
        self.state[2] = wrap_angle(yaw + angular * dt)

        jacobian = np.eye(5)
        jacobian[0, 2] = -linear * dt * sine
        jacobian[0, 3] = dt * cosine
        jacobian[1, 2] = linear * dt * cosine
        jacobian[1, 3] = dt * sine
        jacobian[2, 4] = dt

        noise = np.zeros((5, 5))
        noise[3, 3] = (self._noise.linear_acceleration_std * dt) ** 2
        noise[4, 4] = (self._noise.angular_acceleration_std * dt) ** 2
        self.covariance = jacobian @ (self.covariance + noise) @ jacobian.T

    def update_encoder(self, linear, angular):
        variances = [self._noise.encoder_linear_std**2, self._noise.encoder_angular_std**2]
        self._correct(np.array([linear, angular]), self.ENCODER_MODEL, np.diag(variances))

    def update_imu(self, angular):
        variance = np.array([[self._noise.imu_angular_std**2]])
        self._correct(np.array([angular]), self.IMU_MODEL, variance)

    def _correct(self, measurement, model, noise):
        innovation = measurement - model @ self.state
        innovation_covariance = model @ self.covariance @ model.T + noise
        gain = self.covariance @ model.T @ np.linalg.inv(innovation_covariance)
        self.state = self.state + gain @ innovation
        self.state[2] = wrap_angle(self.state[2])
        residual = np.eye(5) - gain @ model
        self.covariance = residual @ self.covariance @ residual.T + gain @ noise @ gain.T
