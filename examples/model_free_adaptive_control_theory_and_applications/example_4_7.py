"""
Example 4.7: FFDL-MFAC of a nonlinear system with a time-varying parameter (Figure 4.8).

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import FullFormDynamicLinearization
from mfac.plants.siso import Example47

from _common import main, simulate

TITLE = 'Example 4.7'


def run():
    return [simulate(Example47(), FullFormDynamicLinearization, 'FFDL', steps=700,
                     ny=1, nu=2, rho=0.7, eta=0.2, labda=7, mu=1, f0=[-2, 0.5, 0.9])]


if __name__ == '__main__':
    main(TITLE, run)
