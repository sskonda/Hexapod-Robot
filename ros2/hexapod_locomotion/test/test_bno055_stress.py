# Author: Sanat Konda
# Date: 2026-12-25
# Purpose: Quantify BNO055 heading contribution and reject magnetic and transport faults.

import math
import pytest
from test_robustness import modules as _modules_fixture, Node, imu, yaw

modules = _modules_fixture

@pytest.mark.parametrize('rate', [-0.5, -0.15, 0., 0.15, 0.5])
def test_fused_heading_faults(modules, monkeypatch, rate):
    m = modules.bno055_publisher
    Node.overrides = {'imu_startup_still_time_sec': 0., 'show_imu_data': False}
    now = [1.]
    field = [(50e-6, 0., 0.)]
    accel = [(0., 0., 9.80665)]
    heading = [0.]
    calibration = [(3, 3, 3, 3)]
    monkeypatch.setattr(m.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(m.BNO055UART, '__init__', lambda self, **kw: None)
    monkeypatch.setattr(m.BNO055UART, 'read_imu_measurements', lambda self: (accel[0], field[0], (0., 0., rate)))
    monkeypatch.setattr(m.BNO055UART, 'read_fused_quaternion', lambda self: yaw.quaternion_from_euler(0, 0, heading[0]))
    monkeypatch.setattr(m.BNO055UART, 'read_calibration_status', lambda self: calibration[0])
    node = m.BNO055Publisher()
    def tick():
        now[0] += .02
        node.ns += 20_000_000
        node.publish_measurements()
    tick()
    assert node.last_yaw_trusted
    for _ in range(200):
        heading[0] += rate * .02
        tick()
        assert node.last_yaw_trusted
    # An equal-strength rotated field can corrupt the fused reading for seconds.
    heading[0] += math.pi / 2
    field[0] = (0., 50e-6, 0.)
    for _ in range(100):
        heading[0] += rate * .02
        tick()
        assert not node.last_yaw_trusted
        assert node.last_yaw_reason == 'innovation_jump'
        q = node.imu_publisher.messages[-1].orientation
        actual = yaw.quaternion_to_yaw(q.x, q.y, q.z, q.w)
        assert yaw.normalize_angle(actual - heading[0] + math.pi/2) == pytest.approx(0., abs=1e-7)
    heading[0] -= math.pi / 2
    field[0] = (50e-6, 0., 0.)
    heading[0] += rate * .02
    tick()
    assert node.last_yaw_trusted
    for invalid_field, invalid_accel in [((75e-6, 0., 0.), accel[0]), ((130e-6, 0., 0.), accel[0]), (field[0], (0., 0., 15.))]:
        field[0], accel[0] = invalid_field, invalid_accel
        heading[0] += rate * .02
        tick()
        assert not node.last_yaw_trusted
    calibration[0] = (0, 0, 0, 0)
    now[0] += node.calibration_status_period_sec
    tick()
    assert node.imu_publisher.messages[-1].angular_velocity_covariance[0] == -1.

@pytest.mark.parametrize('physical_rate', [-.35, -.12, 0., .12, .35])
@pytest.mark.parametrize('bias', [-.01, 0., .01])
def test_odometry_observes_actual_yaw_not_gait_intent(modules, monkeypatch, physical_rate, bias):
    m = modules.locomotion
    now = [1.]
    monkeypatch.setattr(m.time, 'monotonic', lambda: now[0])
    Node.overrides = {'use_imu': True, 'use_imu_for_odom': True}
    node = m.LocomotionNode()
    model = m.LocomotionNode()
    model.use_imu_for_odom = False
    for _ in range(500):
        now[0] += .02
        node.ns += 20_000_000
        node.imu_callback(imu(stamp=node.ns, gyro=physical_rate + bias))
        node._publish_odometry(.02, False)
        model._publish_odometry(.02, False)
    actual = yaw.normalize_angle(physical_rate * 10)
    assert abs(yaw.normalize_angle(node.odom_theta_rad - actual)) == pytest.approx(abs(bias) * 10)
    assert model.odom_theta_rad == 0.
    assert node.odom_x_m == node.odom_y_m == 0.
    # A replayed sample must not refresh odometry, even if received recently.
    last = node.last_imu_update_monotonic
    node.imu_callback(imu(stamp=node.ns, gyro=99))
    assert node.last_imu_update_monotonic == last
    node.ns += int((node.imu_timeout_sec + .01)*1e9)
    assert not node.imu_is_fresh()
    node.imu_callback(imu(stamp=node.ns-1000_000_000, gyro=99))
    assert not node.imu_is_fresh()
    msg = imu(stamp=node.ns, gyro=99)
    msg.angular_velocity_covariance[0] = -1.
    node.imu_callback(msg)
    before = node.odom_theta_rad
    node._publish_odometry(.02, False)
    assert node.odom_theta_rad == before

@pytest.mark.parametrize('rate', [-.5, .5])
def test_raw_magnetic_heading_wrap_and_failure(modules, monkeypatch, rate):
    m = modules.bno055_publisher
    Node.overrides = {'mode': 'AMG_MODE', 'imu_startup_still_time_sec': 0., 'show_imu_data': False}
    now, heading = [1.], [2.8 if rate > 0 else -2.8]
    field, accel, gyro = [(90e-6, 0., 0.)], [(0., 0., 9.80665)], [(0., 0., rate)]
    calibration = [(3, 3, 3, 3)]
    monkeypatch.setattr(m.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(m.BNO055UART, '__init__', lambda self, **kw: None)
    monkeypatch.setattr(m.BNO055UART, 'read_imu_measurements', lambda self: (accel[0], field[0], gyro[0]))
    monkeypatch.setattr(m.BNO055UART, 'read_calibration_status', lambda self: calibration[0])
    node = m.BNO055Publisher()

    def tick():
        now[0] += .02
        node.ns += 20_000_000
        node.publish_measurements()

    def magnetic(offset=0.):
        field[0] = (50e-6*math.cos(heading[0]+offset), -50e-6*math.sin(heading[0]+offset), 0.)

    # An invalid startup field must not permanently poison initial acquisition.
    tick()
    assert not node.last_yaw_trusted
    magnetic()
    tick()
    assert node.last_yaw_trusted
    for i in range(700):
        heading[0] += rate*.02
        magnetic()
        tick()
        assert node.last_yaw_trusted
        assert abs(yaw.normalize_angle(node.yaw_filter.yaw_rad-heading[0])) < 1e-7
    for i in range(100):
        heading[0] += rate*.02
        magnetic(math.pi/2)
        tick()
        assert not node.last_yaw_trusted
        assert node.last_yaw_reason == 'innovation_jump'
        assert abs(yaw.normalize_angle(node.yaw_filter.yaw_rad-heading[0])) < 1e-7
    for bad_field in (None, (0., 0., 50e-6), (math.nan, 0., 0.)):
        field[0] = bad_field
        heading[0] += rate*.02
        tick()
        assert not node.last_yaw_trusted
    for bad_calibration in ((3, 3, 0, 3), (3, 3, 3, 0)):
        calibration[0] = bad_calibration
        now[0] += node.calibration_status_period_sec
        magnetic()
        tick()
        assert not node.last_yaw_trusted
        assert node.last_yaw_reason == 'low_calibration'
    calibration[0] = (3, 0, 3, 3)
    now[0] += node.calibration_status_period_sec
    magnetic()
    before = node.yaw_filter.yaw_rad
    tick()
    assert node.yaw_filter.yaw_rad == before
    assert node.imu_publisher.messages[-1].angular_velocity_covariance[0] == -1.
    assert node.imu_publisher.messages[-1].orientation_covariance[0] == -1.
    assert node.last_yaw_reason == 'gyro_uncalibrated'
    count = len(node.imu_publisher.messages)
    gyro[0] = None
    tick()
    assert len(node.imu_publisher.messages) == count
    gyro[0] = (0., 0., rate)
    accel[0] = (math.nan, 0., 0.)
    tick()
    assert len(node.imu_publisher.messages) == count
