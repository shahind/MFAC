import math

import numpy as np

from ... import PlantInterface
from ..base import DiscretePlant

# A simple SISO model based on "A novel concept of VTOL bi-rotor UAV based on moving mass control" paper
# By Shahin Darvishpoor, Jafar Roshanian, Morteza Tayefi, In: Aerospace Science and Technology, 2020
# X = size [2]
# Y : with size [1]
# U : size [1]
# I * dd_theta = -chi*m*g*cos(theta) + Ycg*m*g*sin(theta)

# model parameters
MASS = 0.05
INERTIA = 0.28
GRAVITY = 9.81
Y_CG = 0.01
TAU = 0.01
INPUT_LIMIT = 0.2


def dynamic(x, u):
    theta, dtheta = float(x[0]), float(x[1])
    u_sat = min(max(float(u), -INPUT_LIMIT), INPUT_LIMIT)
    ddtheta = (-u_sat * MASS * GRAVITY * math.cos(theta) + Y_CG * MASS * GRAVITY * math.sin(theta)) / INERTIA
    dtheta += TAU * ddtheta
    theta += TAU * dtheta
    return theta, dtheta


class MMC1DOF(DiscretePlant):
    number_of_states = 2

    @PlantInterface.initializer
    def __init__(self,
                 initial_state=np.array([0.0, 0.0]),
                 ):
        self._initialize(initial_state)

    def _dynamics(self, k, states, inputs):
        return dynamic(states[k], inputs[k, 0])
