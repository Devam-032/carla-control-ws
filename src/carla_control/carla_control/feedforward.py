"""Steady-state feedforward steering for the dynamic bicycle model."""


def understeer_gradient(m, lf, lr, Cf, Cr):
    """
    Return the understeer gradient K_us [rad / (m/s^2)].

    Cf and Cr are per tyre (two tyres per axle), as in the LQR model.
    """
    L = lf + lr
    return m * (lr * Cr - lf * Cf) / (2.0 * Cf * Cr * L)


def feedforward_steer(vx, kappa, m, lf, lr, Cf, Cr):
    """
    Return the steering angle [rad] that holds a steady bend.

    delta = (L + K_us * vx^2) * kappa

    This is the steady state of the same model the LQR gains come from.
    The speed term multiplies: there is no speed where it blows up.
    """
    return (lf + lr + understeer_gradient(m, lf, lr, Cf, Cr) * vx**2) * kappa
