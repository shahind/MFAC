"""
Example 5.4 (book Figure 5.4): CFDL-MFAC and PFDL-MFAC of a coupled non-minimum-phase system.

The loops are very sensitive during their start-up transient: the CFDL run has a
larger spike than the figure (a few hundred against 60) before it settles, and
the later bursts of the figure are smaller or absent.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
import numpy as np

from mfac.controllers import (CompactFormDynamicLinearization,
                              PartialFormDynamicLinearization)
from mfac.plants.mimo import Example54

from _common import main, simulate

TITLE = 'Example 5.4 (book Figure 5.4)'


def run():
    settings = dict(rho=0.5, eta=0.5, labda=0.01, mu=1)
    return [simulate(Example54(), CompactFormDynamicLinearization, 'CFDL', steps=800,
                     f0=0.5 * np.eye(2), **settings),
            simulate(Example54(), PartialFormDynamicLinearization, 'PFDL', steps=800,
                     nu=3, f0=0.5 * np.eye(2), **settings)]


if __name__ == '__main__':
    main(TITLE, run)
