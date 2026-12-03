"""
MISO and MIMO plants of the simulation examples in chapter 5 of Z. Hou and
S. Jin, "Model Free Adaptive Control: Theory and Applications", CRC Press, 2014.

``reference(steps)`` returns an array whose row ``k`` is the target of simulation
step ``k - 1``, timed as in the figures of the book.
"""
import numpy as np

from ..base import DifferenceEquationPlant
from ..siso.book import _square, _time
from .model1 import Model1


class Example51(DifferenceEquationPlant):
    """Two-input single-output nonlinear system, eq. (5.41)."""

    number_of_inputs = 2
    INITIAL_OUTPUTS = (1.0, 0.5)
    INITIAL_INPUTS = ((1.0, 1.0), (1.0, 1.0))

    def equation(self, k, y, u):
        u1, u2 = u(0, 0), u(0, 1)
        return (5 * y(0) + 2 * u1 - 3 * u2 ** 2 + 2 * u1 ** 2) / (5 + u1 + 5 * u2)

    @staticmethod
    def reference(steps=1000):
        return _square(_time(steps, 1), 100)


class Example52(Model1):
    """Coupled time-varying two-input two-output nonlinear system, eq. (5.43)."""

    INITIAL_STATES = ((0.5, 0.0, 0.5, 0.0), (0.5, 0.0, 0.5, 0.0))
    INITIAL_INPUTS = ((0.0, 0.0),)

    def __init__(self):
        self.period = 1500
        self._initialize(history=self.INITIAL_STATES)

    @staticmethod
    def reference(steps=1500):
        k = _time(steps, 2)  # eq. (5.44) defines y*(k); timed as in Figure 5.2
        y1 = 0.5 + 0.25 * np.cos(0.25 * np.pi * k / 100) + 0.25 * np.sin(0.5 * np.pi * k / 100)
        y2 = 0.5 + 0.25 * np.sin(0.25 * np.pi * k / 100) + 0.25 * np.sin(0.5 * np.pi * k / 100)
        return np.column_stack((y1, y2))


class Example53(DifferenceEquationPlant):
    """Two-input single-output system with fast time-varying parameters, eq. (5.88)."""

    number_of_inputs = 2
    INITIAL_OUTPUTS = (0.1, 1.0)
    INITIAL_INPUTS = ((0.1, 0.2), (0.1, 0.2))

    def equation(self, k, y, u):
        a = np.floor(k / 50 + 0.5)
        b = np.sin(k / 100)
        return (y(0) * u(0, 0) ** 2 + a * u(0, 1) - b * u(1, 0) * y(1) ** 2
                + u(1, 1) ** 2)

    @staticmethod
    def reference(steps=1000):
        return 0.5 * _square(_time(steps, 1), 100)


class Example54(DifferenceEquationPlant):
    """
    Coupled non-minimum-phase two-input two-output system, eq. (5.90).

    The equation of y2 follows the curves of Figures 5.4 and 5.6: its
    denominator uses y2 (printed y1, which diverges) and its third input term is
    1.4 u2(k-2) (printed 1.4 u2(k)). The figures also start from zero inputs.
    """

    number_of_inputs = 2
    number_of_outputs = 2
    column_vectors = True
    INITIAL_OUTPUTS = ((0.0, 0.0), (1.0, 1.0), (0.0, 0.0))
    INITIAL_INPUTS = ((0.0, 0.0), (0.0, 0.0))

    def equation(self, k, y, u):
        y10, y11 = y(0, 0), y(1, 0)
        y20, y21, y22 = y(0, 1), y(1, 1), y(2, 1)
        y1 = ((2.5 * y10 * y11 + 0.09 * u(0, 0) * u(1, 0)) / (1 + y10 ** 2 + y11 ** 2)
              + 1.2 * u(0, 0) + 1.6 * u(2, 0) + 0.09 * u(0, 0) * u(1, 1) + 0.5 * u(0, 1)
              + 0.7 * np.sin(0.5 * (y10 + y11)) * np.cos(0.5 * (y10 + y11)))
        y2 = (5 * y20 * y21 / (1 + y20 ** 2 + y21 ** 2 + y22 ** 2)
              + u(0, 1) + 1.1 * u(1, 1) + 1.4 * u(2, 1) + 0.5 * u(0, 0))
        return y1, y2

    @staticmethod
    def reference(steps=800):
        k = _time(steps)
        return np.column_stack((5 * np.sin(k / 50) + 2 * np.cos(k / 20),
                                2 * np.sin(k / 50) + 5 * np.cos(k / 20)))
