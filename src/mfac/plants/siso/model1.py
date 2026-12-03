import numpy as np

from ... import PlantInterface
from ..base import DiscretePlant


# A simple SISO model based on "Model Free Adaptive Control" book
# X = Y : with size [1]
# U : size [1]
def dynamic(x, u, prev_x, prev_u):
    curr_u = 1.5 * u - 1.5 * u ** 2 + 0.5 * u ** 3
    prev_u = 1.5 * prev_u - 1.5 * prev_u ** 2 + 0.5 * prev_u ** 3
    next_x = 0.6 * x - 0.1 * prev_x + 1.2 * curr_u - 0.1 * prev_u
    return next_x


class Model1(DiscretePlant):
    @PlantInterface.initializer
    def __init__(self,
                 initial_state=np.array([0]),
                 ):
        self._initialize(initial_state)

    def _dynamics(self, k, states, inputs):
        previous = max(k - 1, 0)
        return dynamic(float(states[k, 0]), float(inputs[k, 0]), float(states[previous, 0]),
                       float(inputs[k - 1, 0]) if k else 0.0)
