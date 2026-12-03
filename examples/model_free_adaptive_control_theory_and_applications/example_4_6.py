"""
Example 4.6 (book Figure 4.7): comparison of CFDL-MFAC and PFDL-MFAC.

The PFDL curves use the printed settings. The CFDL loop diverges with them;
eta = 0.2 and rho = 0.3 follow the figure after the initial transient.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import (CompactFormDynamicLinearization,
                              PartialFormDynamicLinearization)
from mfac.plants.siso import Example46

from _common import main, simulate

TITLE = 'Example 4.6 (book Figure 4.7)'


def run():
    return [simulate(Example46(), CompactFormDynamicLinearization, 'CFDL', steps=800,
                     rho=0.3, eta=0.2, labda=0.01, mu=1, f0=1),
            simulate(Example46(), PartialFormDynamicLinearization, 'PFDL', steps=800,
                     nu=3, rho=0.5, eta=0.5, labda=0.01, mu=1, f0=[1, 0, 0])]


if __name__ == '__main__':
    main(TITLE, run)
