"""
Example 5.1 (book Figure 5.1): CFDL-MFAC of a two-input single-output system.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import CompactFormDynamicLinearization
from mfac.plants.mimo import Example51

from _common import main, simulate

TITLE = 'Example 5.1 (book Figure 5.1)'


def run():
    return [simulate(Example51(), CompactFormDynamicLinearization, 'CFDL', steps=1000,
                     rho=1, eta=1, labda=3, mu=1, f0=[[0.5, -0.2]])]


if __name__ == '__main__':
    main(TITLE, run)
