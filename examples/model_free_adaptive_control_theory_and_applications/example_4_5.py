"""
Example 4.5 (book Figures 4.5 and 4.6): PFDL-MFAC with a constant and a time-varying parameter.

The figures are reproduced with rho = 0.4. The printed 0.5 gives a visibly
under-damped response.

Z. Hou and S. Jin, "Model Free Adaptive Control: Theory and Applications",
CRC Press, 2014.
"""
from mfac.controllers import PartialFormDynamicLinearization
from mfac.plants.siso import Example45

from _common import main, simulate

TITLE = 'Example 4.5 (book Figures 4.5 and 4.6)'


def run():
    settings = dict(nu=3, rho=0.4, eta=0.5, labda=0.01, mu=1, f0=[1, 0, 0],
                    reset_on_small_input=False)
    return [simulate(Example45(), PartialFormDynamicLinearization, 'a(k)=1', steps=800, **settings),
            simulate(Example45(time_varying=True), PartialFormDynamicLinearization, 'a(k) varying', steps=800, **settings)]


if __name__ == '__main__':
    main(TITLE, run)
