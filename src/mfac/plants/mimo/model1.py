import math

import numpy as np

from ... import PlantInterface
from ..base import DiscretePlant


# A simple MIMO model based on "Model Free Adaptive Control" book, eq. (5.43)
# X : size [4]
# Y : size [2]
# U : size [2]

def dynamic(x, u, k, period=1500):
    a = 1 + 0.1 * math.sin(2 * math.pi * k / period)
    b = 1 + 0.1 * math.cos(2 * math.pi * k / period)
    x11, x12, x21, x22 = (float(v) for v in x)
    return (x11 ** 2 / (1 + x11 ** 2) + 0.3 * x12,
            x11 ** 2 / (1 + x12 ** 2 + x21 ** 2 + x22 ** 2) + a * float(u[0]),
            x21 ** 2 / (1 + x21 ** 2) + 0.2 * x22,
            x21 ** 2 / (1 + x11 ** 2 + x12 ** 2 + x22 ** 2) + b * float(u[1]))


class Model1(DiscretePlant):
    number_of_inputs = 2
    number_of_states = 4
    number_of_outputs = 2
    column_vectors = True

    @PlantInterface.initializer
    def __init__(self,
                 initial_state=np.array([0]),
                 period=1500,  # period of the time-varying input gains
                 ):
        self._initialize(initial_state)

    def _dynamics(self, k, states, inputs):
        return dynamic(states[k], inputs[k], k + 1, self.period)

    def _output(self, state):
        return state[[0, 2]]
