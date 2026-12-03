"""
Example 4.8 (book Figure 4.9): FFDL-MFAC of a system with an input dead zone.

The figure is reproduced with lambda = 0.01 and rho = 0.6. The text keeps
lambda = 7 and rho = 0.7 of example 4.7.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import FullFormDynamicLinearization
from mfac.plants.siso import Example48

from _common import main, simulate

TITLE = 'Example 4.8 (book Figure 4.9)'


def run():
    return [simulate(Example48(), FullFormDynamicLinearization, 'FFDL', steps=700,
                     ny=1, nu=2, rho=0.6, eta=0.2, labda=0.01, mu=1, f0=[2, 0.5, 0.2],
                     reset_on_small_input=False)]


if __name__ == '__main__':
    main(TITLE, run)
