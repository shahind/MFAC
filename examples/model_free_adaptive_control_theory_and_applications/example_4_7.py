"""
Example 4.7 (book Figure 4.8): FFDL-MFAC of a nonlinear system with a time-varying parameter.

The figure is reproduced with lambda = 8 (printed 7) and f(1) = [-2, 0.5, 0.2]
(printed last element 0.9).

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import FullFormDynamicLinearization
from mfac.plants.siso import Example47

from _common import main, simulate

TITLE = 'Example 4.7 (book Figure 4.8)'


def run():
    return [simulate(Example47(), FullFormDynamicLinearization, 'FFDL', steps=700,
                     ny=1, nu=2, rho=0.7, eta=0.2, labda=8, mu=1, f0=[-2, 0.5, 0.2],
                     reset_on_small_input=False)]


if __name__ == '__main__':
    main(TITLE, run)
