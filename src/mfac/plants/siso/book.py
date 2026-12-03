"""
SISO plants of the simulation examples in chapter 4 of Z. Hou and S. Jin,
"Model Free Adaptive Control: Theory and Applications", CRC Press, 2014.

Every class provides ``reference(steps)``, whose element ``k`` is the desired
output y*(k+1) of the book. Where a printed equation disagrees with the
corresponding figure of the book, the figure is followed and noted.
"""
import numpy as np

from ..base import DifferenceEquationPlant


def _round(x):
    """Round half away from zero, as in the book's (MATLAB) simulations."""
    return np.floor(np.asarray(x, dtype=float) + 0.5)


def _square(k, period):
    """(-1) ^ round(k / period)"""
    return np.where(_round(k / period) % 2 == 0, 1.0, -1.0)


def _time(steps):
    return np.arange(steps + 1, dtype=float)


class Example41(DifferenceEquationPlant):
    """Nonlinear system with time-varying structure, parameter and order."""

    INITIAL_OUTPUTS = (-1.0, 1.0)
    INITIAL_INPUTS = (0.0, 0.0)

    def equation(self, k, y, u):
        if k <= 500:
            return y(0) / (1 + y(0) ** 2) + u(0) ** 3
        a = float(_round(k / 500))
        return ((y(0) * y(1) * y(2) * u(1) * (y(2) - 1) + a * u(0))
                / (1 + y(1) ** 2 + y(2) ** 2))

    @staticmethod
    def reference(steps=1000):
        k = _time(steps)
        # the book prints round(k/500); Figure 4.1 shows round(k/100)
        square = 0.5 * _square(k, 100)
        smooth = 0.5 * np.sin(k * np.pi / 100) + 0.3 * np.cos(k * np.pi / 50)
        return np.where((k > 300) & (k <= 700), smooth, square)


class Example42(DifferenceEquationPlant):
    """Nonlinear non-minimum-phase system with time-varying structure and order."""

    INITIAL_OUTPUTS = (-1.0, 1.0)
    INITIAL_INPUTS = (0.0, 0.0)

    def equation(self, k, y, u):
        if k <= 500:
            return (5 * y(0) * y(1) / (1 + y(0) ** 2 + y(1) ** 2 + y(2) ** 2)
                    + u(0) + 1.1 * u(1))
        return (2.5 * y(0) * y(1) / (1 + y(0) ** 2 + y(1) ** 2)
                + 1.2 * u(0) + 1.4 * u(1)
                + 0.7 * np.sin(0.5 * (y(0) + y(1))) * np.cos(0.5 * (y(0) + y(1))))

    @staticmethod
    def reference(steps=1000):
        k = _time(steps)
        smooth = 5 * np.sin(k * np.pi / 50) + 2 * np.cos(k * np.pi / 100)
        return np.where((k > 300) & (k <= 700), 5 * _square(k, 100), smooth)


class Example43(DifferenceEquationPlant):
    """Linear system with time-varying structure and large time-varying delays."""

    INITIAL_OUTPUTS = (-1.0, 1.0)
    INITIAL_INPUTS = (0.0, 0.0)

    def equation(self, k, y, u):
        delay = 2 * min((k - 1) // 200, 4)
        b = 0.1 + 0.1 * float(_round(k / 100))
        return 1.5 * y(0) - 0.7 * y(1) + 0.1 * (u(delay) + b * u(delay + 1))

    @staticmethod
    def reference(steps=1000):
        # printed as 0.5 + 0.5*0.1^round(k/200); Figure 4.3 shows (-1)^round(k/200)
        return 0.5 + 0.5 * _square(_time(steps), 200)


class _PFDLExample(DifferenceEquationPlant):
    """Initial conditions shared by examples 4.4 - 4.6."""

    INITIAL_OUTPUTS = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0)
    INITIAL_INPUTS = (0.0, 0.0, 0.0, 0.0, 0.0)


class Example44(_PFDLExample):
    """Non-minimum-phase nonlinear system switching to a linear system."""

    def equation(self, k, y, u):
        if k <= 200:
            return (2.5 * y(0) * y(1) / (1 + y(0) ** 2 + y(1) ** 2)
                    + 0.7 * np.sin(0.5 * (y(0) + y(1))) + 1.4 * u(1) + 1.2 * u(0))
        return (-0.1 * y(0) - 0.2 * y(1) - 0.3 * y(2)
                + 0.1 * u(0) + 0.02 * u(1) + 0.03 * u(2))

    @staticmethod
    def reference(steps=400):
        return 5 * _square(_time(steps), 80)


def example45_parameter(k):
    """The time-varying a(k) of the second simulation of example 4.5."""
    if k <= 100:
        return 0.0
    if k <= 300:
        return 1.0
    if k <= 500:
        return 2.0
    return 3.0


class Example45(_PFDLExample):
    """Nonlinear system; ``time_varying`` selects the changing a(k) of Figure 4.6."""

    def __init__(self, time_varying=False, initial_outputs=None):
        self.time_varying = time_varying
        super().__init__(initial_outputs)

    def equation(self, k, y, u):
        a = example45_parameter(k) if self.time_varying else 1.0
        return ((y(0) * y(1) * y(2) * u(1) * (y(0) - 1) + (1 + a) * u(0))
                / (1 + y(0) ** 2 + y(1) ** 2 + y(2) ** 2))

    @staticmethod
    def reference(steps=800):
        return 0.5 * _square(_time(steps), 50)


class Example46(_PFDLExample):
    """Non-minimum-phase nonlinear system with time-varying structure and order."""

    def equation(self, k, y, u):
        if k <= 400:
            return (2.5 * y(0) * y(1) / (1 + y(0) ** 2 + y(1) ** 2)
                    + 1.2 * u(0) + 0.09 * u(0) * u(1) + 1.6 * u(2)
                    + 0.7 * np.sin(0.5 * (y(0) + y(1))) * np.cos(0.5 * (y(0) + y(1))))
        return (5 * y(0) * y(1) / (1 + y(0) ** 2 + y(1) ** 2 + y(2) ** 2)
                + u(0) + 1.1 * u(1))

    @staticmethod
    def reference(steps=800):
        k = _time(steps)
        return 5 * np.sin(k / 50) + 2 * np.cos(k / 20)


class _FFDLExample(DifferenceEquationPlant):
    """Initial conditions shared by examples 4.7 - 4.9."""

    INITIAL_OUTPUTS = (0.0, 0.0, 0.0, 1.0, 0.2, 0.0)
    INITIAL_INPUTS = (0.0, 0.0, 0.0, 0.0, 0.5)


class Example47(_FFDLExample):
    """Nonlinear system with a fast time-varying parameter."""

    def equation(self, k, y, u):
        a = 4 * float(_round(k / 100)) + np.sin(k / 100)
        return (-0.9 * y(0) + (a + 1) * u(0)) / (1 + y(0) ** 2)

    @staticmethod
    def reference(steps=700):
        k = _time(steps)
        # the printed formula lost its (-1); see Figure 4.8
        return np.where(k <= 490, 0.4 * _square(k, 50), 0.1 + 0.1 * _square(k, 50))


class Example48(_FFDLExample):
    """Linear dynamics behind an input dead zone."""

    def equation(self, k, y, u):
        def dead_zone(v):
            # printed threshold "2"; the offset 0.2 and Figure 4.9 imply 0.2
            return 0.0 if abs(v) <= 0.2 else v - 0.2 * np.sign(v)

        return 1.6 * y(0) - 0.63 * y(1) + dead_zone(u(0)) - 0.5 * dead_zone(u(1))

    @staticmethod
    def reference(steps=700):
        k = _time(steps)
        # printed as a period of 50 before step 490; Figure 4.9 shows 100
        return np.where(k <= 490, 5 * _square(k, 100), 3.5 + 0.5 * _square(k, 100))


class Example49(_FFDLExample):
    """Open-loop unstable linear system with time-varying structure."""

    def equation(self, k, y, u):
        drive = 0.1 * u(0) + 0.02 * u(1) + 0.03 * u(2)
        if k <= 400:
            return 0.55 * y(0) + 0.46 * y(1) + 0.07 * y(2) + drive
        return -0.1 * y(0) - 0.2 * y(1) - 0.3 * y(2) + drive

    @staticmethod
    def reference(steps=800):
        k = _time(steps)
        return 2 * np.sin(k / 50) + np.cos(k / 20)
