import numpy as np
import pytest

from carla_control.feedforward import feedforward_steer

M, IZ, LF, LR, CF, CR = 1845.0, 1388.0, 1.657, 1.348, 80000.0, 80000.0


def steady_state_of_model(vx, kappa, m, lf, lr, cf, cr):
    """Solve the bicycle model for vy' = r' = 0 at yaw rate vx * kappa."""
    r = vx * kappa
    a = np.array([
        [-2 * (cf + cr) / (m * vx), 2 * cf / m],
        [-2 * (cf * lf - cr * lr) / (IZ * vx), 2 * cf * lf / IZ],
    ])
    b = np.array([
        (vx + 2 * (cf * lf - cr * lr) / (m * vx)) * r,
        2 * (cf * lf**2 + cr * lr**2) / (IZ * vx) * r,
    ])
    return np.linalg.solve(a, b)[1]


@pytest.mark.parametrize('vx', [3, 8, 12, 16, 16.14, 17, 20, 30])
@pytest.mark.parametrize('cf, cr', [(CF, CR), (70000.0, 95000.0)])
def test_matches_the_vehicle_model(vx, cf, cr):
    args = (vx, 0.02, M, LF, LR, cf, cr)
    assert feedforward_steer(*args) == pytest.approx(steady_state_of_model(*args))


def test_steers_into_the_bend_at_every_driving_speed():
    for vx in np.arange(3.0, 40.0, 0.1):
        assert feedforward_steer(vx, 0.02, M, LF, LR, CF, CR) > 0
        assert feedforward_steer(vx, -0.02, M, LF, LR, CF, CR) < 0


def test_is_zero_on_a_straight():
    assert feedforward_steer(20.0, 0.0, M, LF, LR, CF, CR) == 0
