"""
Example 5.2 (book Figure 5.2): CFDL-MFAC of a coupled two-input two-output system.

The estimates of the figure start from off-diagonal elements 0.1 (printed 0)
and are not reset when those change sign.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import CompactFormDynamicLinearization
from mfac.plants.mimo import Example52

from _common import main, simulate

TITLE = 'Example 5.2 (book Figure 5.2)'


def run():
    return [simulate(Example52(), CompactFormDynamicLinearization, 'CFDL', steps=1500,
                     rho=1, eta=1, labda=0.5, mu=1, f0=[[0.5, 0.1], [0.1, 0.5]],
                     coupling_reset=False)]


if __name__ == '__main__':
    main(TITLE, run)
