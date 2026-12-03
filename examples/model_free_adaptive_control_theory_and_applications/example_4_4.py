"""
Example 4.4 (book Figure 4.4): PFDL-MFAC of a system switching from nonlinear to linear.

The figure is reproduced with eta = 0.75 (printed 0.5). The PID controller the
book compares against is not included.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import PartialFormDynamicLinearization
from mfac.plants.siso import Example44

from _common import main, simulate

TITLE = 'Example 4.4 (book Figure 4.4)'


def run():
    return [simulate(Example44(), PartialFormDynamicLinearization, 'PFDL', steps=400,
                     nu=3, rho=0.5, eta=0.75, labda=0.01, mu=1, f0=[1, 0, 0],
                     reset_on_small_input=False)]


if __name__ == '__main__':
    main(TITLE, run)
