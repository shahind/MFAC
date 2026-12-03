"""
Common core of the dynamic-linearization MFAC schemes.

CFDL, PFDL and FFDL share one data model (Hou & Jin, "Model Free Adaptive
Control: Theory and Applications", chapters 4 and 5)::

    dy(k+1) = Phi(k) * dH(k)
    dH(k)   = [dy(k), ..., dy(k-Ly+1), du(k), ..., du(k-Lu+1)]

where FFDL uses pseudo orders (Ly, Lu), PFDL is the case (0, L) and CFDL is the
case (0, 1). The same code therefore covers SISO, MISO and MIMO plants.

Estimator, eqs. (4.65) and (5.99)::

    Phi(k) = Phi(k-1) + eta * (dy(k) - Phi(k-1) dH(k-1)) dH(k-1)^T
                              / (mu + ||dH(k-1)||^2)

Controller, eqs. (4.67) and (5.102), with ``lead`` the block that multiplies
du(k) and ``others`` all remaining blocks::

    du(k) = Phi_lead^T (rho_lead (y*(k+1) - y(k)) - sum_others rho_i Phi_i dH_i)
            / (lambda + ||Phi_lead||^2)

where the norm of a matrix is its spectral (induced 2-) norm.
"""
import numpy as np

from .. import MFACInterface


def _matrix(value, shape):
    # a copy viewed as np.matrix; view() avoids the cost of the matrix constructor
    return np.array(value, dtype=float).reshape(shape).view(np.matrix)


class DynamicLinearizationController(MFACInterface):
    def _setup(self, ny, nu):
        """Validate the parameters and prepare the controller state."""
        if int(ny) != ny or ny < 0:
            raise ValueError("ny must be a non-negative integer")
        if int(nu) != nu or nu < 1:
            raise ValueError("the input length constant must be a positive integer")
        if self.mu <= 0:
            raise ValueError("mu must be positive")
        if self.labda < 0:
            raise ValueError("labda must not be negative")
        if self.alpha is not None and self.b2 is None:
            raise ValueError("alpha requires b2")

        self._ny = int(ny)
        self._nu = int(nu)
        self.max_iterations = int(self.max_steps)
        self.Yd = self.reference_output
        self.is_mimo = self.mimo

        p = self._p = int(self.model.number_of_outputs)
        m = self._m = int(self.model.number_of_inputs)
        columns = self._columns = self._ny * p + self._nu * m
        self._lead = slice(self._ny * p, self._ny * p + m)
        self._siso = p == 1 and m == 1

        reference = np.asarray(self.reference_output, dtype=float)
        if reference.size % p or reference.size // p < self.max_iterations + 1:
            raise ValueError(
                "reference_output needs at least max_steps + 1 = %d samples of %d output(s)"
                % (self.max_iterations + 1, p))
        self._reference = reference.reshape(-1, p)

        rho = np.asarray(self.rho, dtype=float).ravel()
        blocks = self._ny + self._nu
        if rho.size == 1:
            rho = np.full(blocks, rho[0])
        elif rho.size != blocks:
            raise ValueError("rho must be a scalar or have %d elements" % blocks)
        self._rho_lead = float(rho[self._ny])
        self._rho_columns = np.concatenate((np.repeat(rho[:self._ny], p),
                                            np.repeat(rho[self._ny:], m)))

        self._f_initial = self._initial_estimate(self.f0)
        self._f_reset = (self._f_initial if self.f_reset is None
                         else self._initial_estimate(self.f_reset))
        self._configure_reset()

        if self.u0 is None:
            self._u_initial = np.zeros((max(2, self._ny + 1, self._nu), m))
        else:
            self._u_initial = np.array(self.u0, dtype=float).reshape(-1, m)
        self.reset()

    def _initial_estimate(self, f0):
        """
        Build the initial pseudo Jacobian / pseudo gradient of shape
        (outputs, Ly*outputs + Lu*inputs). ``f0`` may be None, a scalar or an
        (outputs x inputs) matrix (both fill the leading block only), or a full
        matrix.
        """
        p, m = self._p, self._m
        f = np.zeros((p, self._columns))
        if p == 1:
            default = np.full((1, m), 0.5)
        else:
            default = 0.5 * np.eye(p, m)

        if f0 is None:
            f[:, self._lead] = default
        else:
            value = np.array(f0, dtype=float)
            if value.size == 1:
                f[:, self._lead] = value.item() * (default != 0)
            elif value.size == p * self._columns:
                f[:] = value.reshape(p, self._columns)
            elif value.size == p * m:
                f[:, self._lead] = value.reshape(p, m)
            else:
                raise ValueError("f0 must be a scalar or have shape (%d, %d) or (%d, %d)"
                                 % (p, m, p, self._columns))
        lead = f[:, self._lead]
        if self._p == 1:
            if not np.all(lead != 0):
                raise ValueError("the initial estimate of every input gain must be non-zero")
        elif not np.all(np.diagonal(lead) != 0):
            raise ValueError("the diagonal of the initial leading block must be non-zero")
        return f

    def _configure_reset(self):
        self._sign_initial = np.sign(self._f_initial[:, self._lead])
        self._lead_reset = self._f_reset[:, self._lead].copy()
        if self._p == 1:
            self._dominant = np.ones(self._sign_initial.shape, dtype=bool)
        else:
            self._dominant = np.eye(self._p, self._m, dtype=bool)
        self._lower = self.epsilon if self.b2 is None else self.b2
        self._upper = None if self.alpha is None else self.alpha * self.b2

    def reset(self):
        """Return the controller to its initial state (the plant is not touched)."""
        p, m, steps = self._p, self._m, self.max_iterations
        self.iteration = 0
        self._f = self._f_initial.copy()
        self._u = 0.0 if self._siso else np.zeros(m)
        self._du = 0.0 if self._siso else np.zeros(m)
        self._h = np.zeros(self._columns)
        self._y = None
        self._U = np.zeros((steps, m))
        self._dU = np.zeros((steps, m))
        self._F = np.zeros((steps, p, self._columns))
        self._count = 0
        if self._siso:
            # single loops run on plain floats, which is much faster than numpy
            self._f = self._f[0].tolist()
            self._h = self._h.tolist()
            self._rho_list = self._rho_columns.tolist()
            self._y = None

    def run(self):
        self.reset()
        warm_up = len(self._u_initial)
        for self.iteration in range(self.max_iterations):
            if self.iteration < warm_up:
                self.calculate_zero_control()
            else:
                self.calculate_control()
            self.model.step(self.u)
            self.iteration_function(self)
        return self

    def calculate_control(self):
        """Estimate the pseudo gradient and compute u(k) for the current iteration."""
        if self._siso:
            self._calculate_control_siso()
            return
        y, dy = self._measure()
        self._estimate(dy)
        h = self._shift(dy)

        lead = self._f[:, self._lead]
        error = self._rho_lead * (self._reference[self.iteration + 1] - y)
        if self._columns > self._m:
            # h[self._lead] is still zero here, so only the "other" blocks contribute
            error -= self._f @ (self._rho_columns * h)
        if self._p > 1 and self._m > 1:
            size = np.linalg.norm(lead, 2) ** 2
        else:
            flat = lead.ravel()
            size = flat @ flat
        du = (error @ lead) / (self.labda + size)
        self._apply(self._u + du, h)

    def calculate_zero_control(self):
        """Apply the prescribed initial input (zero unless ``u0`` is given)."""
        if self._siso:
            _, dy = self._measure_siso()
            u = float(self._u_initial[self.iteration, 0])
            self._apply_siso(u, self._shift_siso(dy))
            return
        _, dy = self._measure()
        self._apply(self._u_initial[self.iteration].copy(), self._shift(dy))

    # single-input single-output loop: the same equations on lists of floats

    def _calculate_control_siso(self):
        y, dy = self._measure_siso()

        f, h, lead = self._f, self._h, self._ny
        norm, innovation = 0.0, dy
        for a, b in zip(f, h):
            norm += b * b
            innovation -= a * b
        gain = self.eta * innovation / (self.mu + norm)
        f = [a + gain * b for a, b in zip(f, h)]
        # reset mechanism (4.8), (4.27), (4.66)
        size = 0.0
        for a in f:
            size += a * a
        threshold = self.epsilon * self.epsilon
        sign = self._sign_initial[0, 0]
        if (size <= threshold or not f[lead] * sign > 0
                or (self.reset_on_small_input and norm <= threshold)):
            f = self._f_reset[0].tolist()
        self._f = f

        h = self._shift_siso(dy)
        pivot = f[lead]
        error = self._rho_lead * (float(self._reference[self.iteration + 1, 0]) - y)
        for r, a, b in zip(self._rho_list, f, h):  # h[lead] is still zero
            error -= r * a * b
        self._apply_siso(self._u + pivot * error / (self.labda + pivot * pivot), h)

    def _measure_siso(self):
        y = self.model.observe(1, full_state=False)[-1]
        y = float(y) if np.ndim(y) == 0 else y.item()
        dy = 0.0 if self._y is None else y - self._y
        self._y = y
        return y, dy

    def _shift_siso(self, dy):
        old, ny = self._h, self._ny
        outputs = [dy] + old[:ny - 1] if ny else []
        return outputs + [0.0] + old[ny:-1]

    def _apply_siso(self, u, h):
        k = self.iteration
        du = u - self._u
        self._u, self._du = u, du
        h[self._ny] = du
        self._h = h
        self._U[k, 0] = u
        self._dU[k, 0] = du
        self._F[k, 0] = self._f
        self._count = k + 1

    def _measure(self):
        y = np.array(self.model.observe(1, full_state=False), dtype=float).reshape(-1)
        dy = y - (y if self._y is None else self._y)
        self._y = y
        return y, dy

    def _estimate(self, dy):
        f, h = self._f, self._h
        norm = h @ h
        innovation = dy - f @ h
        f += np.multiply.outer(self.eta * innovation / (self.mu + norm), h)

        if self._siso:
            # reset mechanism (4.8), (4.27), (4.66)
            index = self._lead.start
            if (f[0] @ f[0] <= self.epsilon ** 2
                    or (self.reset_on_small_input and norm <= self.epsilon ** 2)
                    or np.sign(f[0, index]) != self._sign_initial[0, 0]):
                f[:] = self._f_reset
        else:
            # reset mechanism (5.10), (5.11), (5.15) on the leading block
            lead = f[:, self._lead]
            magnitude = np.abs(lead)
            flipped = np.sign(lead) != self._sign_initial
            dominant = flipped | (magnitude < self._lower)
            if self._upper is not None:
                dominant |= magnitude > self._upper
            coupling = flipped & bool(self.coupling_reset)
            if self.b1 is not None:
                coupling |= magnitude > self.b1
            np.copyto(lead, self._lead_reset,
                      where=np.where(self._dominant, dominant, coupling))

    def _shift(self, dy):
        """Build dH(k) from dH(k-1) and dy(k); the du(k) slot is left at zero."""
        old, h = self._h, np.zeros(self._columns)
        p, m = self._p, self._m
        split = self._ny * p
        if self._ny:
            h[:p] = dy
            h[p:split] = old[:split - p]
        h[split + m:] = old[split:self._columns - m]
        return h

    def _apply(self, u, h):
        self._du = u - self._u
        self._u = u
        h[self._lead] = self._du
        self._h = h
        k = self.iteration
        self._U[k] = u
        self._dU[k] = self._du
        self._F[k] = self._f
        self._count = k + 1

    # current values as column matrices, as expected by plants and iteration functions

    @property
    def u(self):
        """Current control input, a column matrix."""
        return _matrix(self._u, (-1, 1))

    @property
    def du(self):
        """Current input increment, a column matrix."""
        return _matrix(self._du, (-1, 1))

    @property
    def f(self):
        """Current pseudo gradient estimate, shape (outputs, length)."""
        return _matrix(self._f, (self._p, self._columns))

    @property
    def U(self):
        """Control inputs per iteration, shape (n,) for one input else (n, inputs)."""
        data = self._U[:self._count]
        return data[:, 0] if self._m == 1 else data

    @property
    def dU(self):
        """Input increments per iteration, shaped like ``U``."""
        data = self._dU[:self._count]
        return data[:, 0] if self._m == 1 else data

    @property
    def F(self):
        """
        Pseudo gradient estimates per iteration: (n,) for SISO CFDL, (n, length)
        for a single output, otherwise (n, outputs, length).
        """
        data = self._F[:self._count]
        if self._p > 1:
            return data
        return data[:, 0, 0] if self._columns == 1 else data[:, 0, :]
