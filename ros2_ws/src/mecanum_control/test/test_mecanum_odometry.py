"""Unit tests for the hardware-free logic in mecanum_odometry."""

from mecanum_control.mecanum_odometry import (
    twist_covariance,
    VX_VARIANCE,
    VY_VARIANCE,
    WZ_VARIANCE,
)


def test_twist_covariance_is_6x6():
    assert len(twist_covariance()) == 36


def test_twist_covariance_fills_vx_vy_wz_only():
    cov = twist_covariance()
    assert [i for i, v in enumerate(cov) if v != 0.0] == [0, 7, 35]
    assert cov[0] == VX_VARIANCE
    assert cov[7] == VY_VARIANCE
    assert cov[35] == WZ_VARIANCE


def test_strafing_is_trusted_less_than_driving_straight():
    # Both in (m/s)^2, so they compare directly.
    assert VY_VARIANCE > VX_VARIANCE


def test_each_call_returns_a_fresh_list():
    # A shared list edited by one message would change the next one.
    first = twist_covariance()
    first[0] = 99.0
    assert twist_covariance()[0] == VX_VARIANCE
