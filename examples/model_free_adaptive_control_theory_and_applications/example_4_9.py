"""
Example 4.9 (book Figure 4.10): FFDL-MFAC of an open-loop unstable linear system.

The figure is reproduced with rho = 0.6 (printed 0.7).

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import FullFormDynamicLinearization
from mfac.plants.siso import Example49

from _common import main, simulate

TITLE = 'Example 4.9 (book Figure 4.10)'


def run():
    return [simulate(Example49(), FullFormDynamicLinearization, 'FFDL', steps=800,
                     ny=1, nu=2, rho=0.6, eta=0.2, labda=0.001, mu=1, f0=[2, 0.5, 0],
                     reset_on_small_input=False)]


if __name__ == '__main__':
    main(TITLE, run)
