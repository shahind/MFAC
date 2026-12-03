"""
Example 4.6: comparison of CFDL-MFAC and PFDL-MFAC (Figure 4.7).

The book prints lambda = 0.01 for the CFDL scheme. With the printed equations
that loop diverges after about 55 steps, so lambda = 0.1 is used here, which
reproduces the initial transient of the figure.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import CompactFormDynamicLinearization, PartialFormDynamicLinearization
from mfac.plants.siso import Example46

from _common import main, simulate

TITLE = 'Example 4.6'


def run():
    return [simulate(Example46(), CompactFormDynamicLinearization, 'CFDL', steps=800,
                     rho=0.5, eta=0.5, labda=0.1, mu=1, f0=1),
            simulate(Example46(), PartialFormDynamicLinearization, 'PFDL', steps=800, **dict(nu=3, rho=0.5, eta=0.5, labda=0.01, mu=1, f0=[1, 0, 0]))]


if __name__ == '__main__':
    main(TITLE, run)
