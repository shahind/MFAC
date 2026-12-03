"""
Example 5.6 (book Figure 5.6): FFDL-MFAC of the system of example 5.4.

The short burst of the figure near step 500 does not appear.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
import numpy as np

from mfac.controllers import FullFormDynamicLinearization
from mfac.plants.mimo import Example54

from _common import main, simulate

TITLE = 'Example 5.6 (book Figure 5.6)'


def run():
    f0 = np.zeros((2, 8))  # blocks: one of dy, then three of du
    f0[:, 2:4] = 0.1 * np.eye(2)
    return [simulate(Example54(), FullFormDynamicLinearization, 'FFDL', steps=800,
                     ny=1, nu=3, rho=0.5, eta=0.1, labda=1, mu=1, f0=f0)]


if __name__ == '__main__':
    main(TITLE, run)
