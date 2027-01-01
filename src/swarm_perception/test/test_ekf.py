import math

import numpy as np
import pytest
from swarm_common.types import Pose2D

from swarm_perception.ekf import DifferentialDriveEkf, EkfNoise, measured_velocity

NOISE = EkfNoise(
    linear_acceleration_std=1.0,
    angular_acceleration_std=4.0,
    encoder_linear_std=0.02,
    encoder_angular_std=0.05,
    imu_angular_std=0.01,
    initial_position_std=0.01,
    initial_yaw_std=0.01,
)
PERIOD = 0.05
ORIGIN = Pose2D(0.0, 0.0, 0.0)


def create_filter(pose=ORIGIN):
    return DifferentialDriveEkf(pose, NOISE)


def test_filter_starts_at_initial_pose():
    pose = create_filter(Pose2D(-8.0, 1.5, 0.3)).pose
    assert (pose.x, pose.y, pose.yaw) == (-8.0, 1.5, 0.3)


def test_prediction_follows_kinematic_model():
    ekf = create_filter(Pose2D(1.0, 2.0, 0.5))
    ekf.state[3:] = [0.4, 0.6]
    ekf.predict(PERIOD)
    assert ekf.pose.x == pytest.approx(1.0 + 0.4 * PERIOD * math.cos(0.5))
    assert ekf.pose.y == pytest.approx(2.0 + 0.4 * PERIOD * math.sin(0.5))
    assert ekf.pose.yaw == pytest.approx(0.5 + 0.6 * PERIOD)


def test_prediction_increases_uncertainty():
    ekf = create_filter()
    before = np.trace(ekf.covariance)
    ekf.predict(PERIOD)
    assert np.trace(ekf.covariance) > before


def test_update_reduces_velocity_uncertainty():
    ekf = create_filter()
    ekf.predict(PERIOD)
    before = ekf.covariance[4, 4]
    ekf.update_encoder(0.3, 0.2)
    after_encoder = ekf.covariance[4, 4]
    ekf.update_imu(0.2)
    assert ekf.covariance[4, 4] < after_encoder < before


def test_fused_rate_trusts_the_imu_more_than_the_encoder():
    ekf = create_filter()
    ekf.predict(PERIOD)
    ekf.update_encoder(0.0, 1.0)
    ekf.update_imu(0.5)
    assert abs(ekf.angular_velocity - 0.5) < abs(ekf.angular_velocity - 1.0)


def test_measurement_corrects_motion_of_the_same_interval():
    ekf = create_filter()
    ekf.predict(PERIOD)
    ekf.update_encoder(0.5, 0.0)
    ekf.update_imu(0.0)
    assert ekf.pose.x == pytest.approx(0.5 * PERIOD, rel=0.2)


def test_filter_tracks_a_circle():
    ekf = create_filter()
    speed, rate = 0.4, 0.5
    steps = round(2.0 * math.pi / rate / PERIOD)
    for _ in range(steps):
        ekf.predict(PERIOD)
        ekf.update_encoder(speed, rate)
        ekf.update_imu(rate)
    assert math.hypot(ekf.pose.x, ekf.pose.y) < 0.05
    assert abs(math.remainder(ekf.pose.yaw - rate * steps * PERIOD, math.tau)) < 0.02


def test_covariance_stays_symmetric_and_positive():
    ekf = create_filter()
    for step in range(500):
        ekf.predict(PERIOD)
        ekf.update_encoder(0.3, math.sin(step))
        ekf.update_imu(math.sin(step))
    assert np.allclose(ekf.covariance, ekf.covariance.T)
    assert np.linalg.eigvalsh(ekf.covariance).min() > -1e-12


def test_velocity_is_recovered_after_lost_messages():
    linear, angular = measured_velocity(Pose2D(0.0, 0.0, 3.1), Pose2D(-0.1, 0.0, -3.1), 0.2)
    assert linear == pytest.approx(0.5)
    assert angular == pytest.approx((math.tau - 6.2) / 0.2)
    assert measured_velocity(Pose2D(0.0, 0.0), Pose2D(-0.1, 0.0), 0.2)[0] == pytest.approx(-0.5)
