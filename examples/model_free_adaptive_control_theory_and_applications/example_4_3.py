"""
Example 4.3 (book Figure 4.3): CFDL-MFAC of a linear system with time-varying delays.

As in the figure, the reset mechanism does not act on a small input change.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import CompactFormDynamicLinearization
from mfac.plants.siso import Example43

from _common import main, simulate

TITLE = 'Example 4.3 (book Figure 4.3)'


def run():
    return [simulate(Example43(), CompactFormDynamicLinearization, 'lambda=%g' % labda, steps=1000,
                     rho=0.6, eta=1, mu=1, labda=labda, f0=2,
                     reset_on_small_input=False)
            for labda in (2, 15)]


if __name__ == '__main__':
    main(TITLE, run)
