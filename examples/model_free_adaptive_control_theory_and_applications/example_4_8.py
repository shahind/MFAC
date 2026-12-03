"""
Example 4.8: FFDL-MFAC of a system with an input dead zone (Figure 4.9).

The text keeps lambda = 7 from example 4.7, which gives a strongly oscillating
loop. The control spikes of the figure point to a much smaller weight, so
lambda = 0.5 is used here.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import FullFormDynamicLinearization
from mfac.plants.siso import Example48

from _common import main, simulate

TITLE = 'Example 4.8'


def run():
    return [simulate(Example48(), FullFormDynamicLinearization, 'FFDL', steps=700,
                     ny=1, nu=2, rho=0.7, eta=0.2, labda=0.5, mu=1, f0=[2, 0.5, 0.2])]


if __name__ == '__main__':
    main(TITLE, run)
