"""
Example 4.1: CFDL-MFAC of a nonlinear system with time-varying structure (Figure 4.1).

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import CompactFormDynamicLinearization
from mfac.plants.siso import Example41

from _common import main, simulate

TITLE = 'Example 4.1'


def run():
    return [simulate(Example41(), CompactFormDynamicLinearization, 'lambda=%g' % labda, steps=1000,
                     rho=0.6, eta=1, mu=1, labda=labda, f0=2)
            for labda in (0.1, 2)]


if __name__ == '__main__':
    main(TITLE, run)
