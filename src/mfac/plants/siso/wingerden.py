import numpy as np

from ... import PlantInterface
from ..base import DiscretePlant

# A fifth order linear SISO model in state space form
# X : size [5]
# Y : size [1]
# U : size [1]
A = np.array([[4.4, 1, 0, 0, 0],
              [-8.09, 0, 1, 0, 0],
              [7.83, 0, 0, 1, 0],
              [-4, 0, 0, 0, 1],
              [0.86, 0, 0, 0, 0]])
B = np.array([0.00098, 0.01299, 0.01859, 0.00330, -0.00002])


class Wingerden(DiscretePlant):
    number_of_states = 5

    @PlantInterface.initializer
    def __init__(self,
                 initial_state=np.array([0]),
                 ):
        self._initialize(initial_state)

    def _dynamics(self, k, states, inputs):
        return A @ states[k] + B * inputs[k, 0]
