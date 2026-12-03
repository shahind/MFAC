"""
Example 5.3 (book Figure 5.3): PFDL-MFAC of a two-input single-output system.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import PartialFormDynamicLinearization
from mfac.plants.mimo import Example53

from _common import main, simulate

TITLE = 'Example 5.3 (book Figure 5.3)'


def run():
    return [simulate(Example53(), PartialFormDynamicLinearization, 'PFDL', steps=1000,
                     nu=3, rho=1, eta=1, labda=22, mu=1,
                     f0=[[-0.5, 1, -0.5, 0, 0, 0]], reset_on_small_input=False)]


if __name__ == '__main__':
    main(TITLE, run)
