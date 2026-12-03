"""
Example 5.2: CFDL-MFAC of a coupled two-input two-output system (Figure 5.2).

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
import numpy as np

from mfac.controllers import CompactFormDynamicLinearization
from mfac.plants.mimo import Example52

from _common import main, simulate

TITLE = 'Example 5.2'


def run():
    return [simulate(Example52(), CompactFormDynamicLinearization, 'CFDL', steps=1500,
                     rho=1, eta=1, labda=0.5, mu=1, f0=0.5 * np.eye(2))]


if __name__ == '__main__':
    main(TITLE, run)
