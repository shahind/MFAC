from .. import MFACInterface
from .base import DynamicLinearizationController


class FullFormDynamicLinearization(DynamicLinearizationController):
    """FFDL-MFAC, eqs. (4.65)-(4.67) for SISO and (5.99)-(5.105) for MIMO plants."""

    @MFACInterface.initializer
    def __init__(self,
                 model,  # plant model
                 iteration_function,  # will be called in each iteration
                 eta,  # 0 <eta <=2   Weighting Factor
                 mu,  # 0 < mu      Weighting Factor
                 rho,  # 0 < rho <= 1 Step Factor, scalar or one per block (ny + nu)
                 labda,  # 0 < labda
                 reference_output,  # at least max_steps + 1 samples
                 max_steps=1000,
                 mimo=False,  # kept for compatibility, detected from the model
                 f0=None,  # initial pseudo gradient / partitioned Jacobian
                 ny=1,  # output pseudo order Ly
                 nu=1,  # input pseudo order Lu
                 epsilon=1e-5,  # reset threshold
                 u0=None,  # inputs applied before control starts
                 b1=None,  # MIMO reset bound of the off-diagonal elements
                 b2=None,  # MIMO reset lower bound of the diagonal elements
                 alpha=None,  # MIMO reset upper bound is alpha * b2
                 f_reset=None,  # value restored by the reset mechanism, default f0
                 reset_on_small_input=True,  # single loops: also reset if |dH| <= epsilon
                 coupling_reset=True,  # MIMO: reset off-diagonals whose sign differs from f0
                 ):
        self._setup(ny=ny, nu=nu)
