"""
Example 4.2 (book Figure 4.2): CFDL-MFAC of a nonlinear non-minimum-phase system.

To reproduce the figure the reset mechanism restores 0.5 and does not act on
a small input change.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import CompactFormDynamicLinearization
from mfac.plants.siso import Example42

from _common import main, simulate

TITLE = 'Example 4.2 (book Figure 4.2)'


def run():
    return [simulate(Example42(), CompactFormDynamicLinearization, 'lambda=%g' % labda, steps=1000,
                     rho=0.6, eta=1, mu=1, labda=labda, f0=2,
                     f_reset=0.5, reset_on_small_input=False)
            for labda in (0.1, 2)]


if __name__ == '__main__':
    main(TITLE, run)
