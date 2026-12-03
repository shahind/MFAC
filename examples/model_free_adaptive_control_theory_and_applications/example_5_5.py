"""
Example 5.5 (book Figure 5.5): FFDL-MFAC of the system of example 5.3.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import FullFormDynamicLinearization
from mfac.plants.mimo import Example53

from _common import main, simulate

TITLE = 'Example 5.5 (book Figure 5.5)'


def run():
    return [simulate(Example53(), FullFormDynamicLinearization, 'FFDL', steps=1000,
                     ny=1, nu=1, rho=1, eta=1, labda=22, mu=1, f0=[[1, -0.5, 1]])]


if __name__ == '__main__':
    main(TITLE, run)
