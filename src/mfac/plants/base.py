"""Shared bookkeeping of the discrete-time sample plants."""
import numpy as np

from .. import PlantInterface


class DiscretePlant(PlantInterface):
    """
    A discrete-time plant. Subclasses set the three ``number_of_*`` class
    attributes and implement ``_dynamics``; they may override ``_output``.

    ``X``, ``Y`` and ``U`` hold ``time + 1`` samples. ``U[0]`` is a zero
    placeholder, so ``U[k + 1]`` is the input applied at time ``k``.
    """

    number_of_inputs = 1
    number_of_states = 1
    number_of_outputs = 1
    column_vectors = False  # report vectors as (n, 1) columns (MIMO plants)

    def _initialize(self, initial_state=None, history=None):
        """
        ``history`` optionally prescribes the states of the first samples, as
        used for the initial conditions of the examples in the book.
        """
        n = self.number_of_states
        if history is None:
            state = np.zeros(n) if initial_state is None else np.array(initial_state, dtype=float).ravel()
            if state.size == 1 and n > 1:
                state = np.full(n, state[0])
            history = state.reshape(1, -1)
        else:
            history = np.array(history, dtype=float).reshape(-1, n)
        if history.shape[1] != n:
            raise ValueError("the initial state must have %d element(s)" % n)
        self._history = history
        self.reset()

    def reset(self):
        self.time = 0
        capacity = 1024
        self._X = np.zeros((capacity, self.number_of_states))
        self._Y = np.zeros((capacity, self.number_of_outputs))
        self._U = np.zeros((capacity, self.number_of_inputs))
        self._X[0] = self._history[0]
        self._Y[0] = self._output(self._X[0])

    def _dynamics(self, k, states, inputs):
        """
        Return the state at time ``k + 1``. ``states[i]`` and ``inputs[i]`` are
        valid for ``i <= k``.
        """
        raise NotImplementedError

    def _output(self, state):
        return state[:self.number_of_outputs]

    def _next_state(self, k, states, inputs):
        if k + 1 < len(self._history):
            return self._history[k + 1]
        return self._dynamics(k, states, inputs)

    def step(self, u):
        k = self.time
        if k + 2 > len(self._X):
            self._X, self._Y, self._U = (np.concatenate((a, np.zeros_like(a)))
                                         for a in (self._X, self._Y, self._U))
        self._U[k + 1] = np.asarray(u, dtype=float).reshape(self.number_of_inputs)
        self._X[k + 1] = self._next_state(k, self._X, self._U[1:])
        self._Y[k + 1] = self._output(self._X[k + 1])
        self.time = k + 1
        return self.y

    def predict(self, u, full_state=True):
        """
        Simulate the inputs ``u`` from the current time without changing the
        plant. Returns the current and predicted states (or outputs).
        """
        u = np.asarray(u, dtype=float).reshape(-1, self.number_of_inputs)
        k = self.time
        states = np.concatenate((self._X[:k + 1], np.zeros((len(u), self.number_of_states))))
        inputs = np.concatenate((self._U[1:k + 1], u))
        for i in range(len(u)):
            states[k + i + 1] = self._next_state(k + i, states, inputs)
        states = states[k:]
        if full_state:
            return self._shape(states)
        return self._shape(np.array([self._output(x) for x in states]))

    def observe(self, time_window, full_state=True):
        data = self._X if full_state else self._Y
        end = self.time + 1
        return self._shape(data[max(end - time_window, 0):end])

    def _shape(self, data):
        if data.shape[1] == 1:
            return data[:, 0]
        return data[:, :, None] if self.column_vectors else data

    def _vector(self, row):
        if self.column_vectors:
            return row.reshape(-1, 1).copy().view(np.matrix)
        return row.copy()

    @property
    def X(self):
        return self._shape(self._X[:self.time + 1])

    @property
    def Y(self):
        return self._shape(self._Y[:self.time + 1])

    @property
    def U(self):
        return self._shape(self._U[:self.time + 1])

    @property
    def x(self):
        return self._vector(self._X[self.time])

    @property
    def y(self):
        return self._vector(self._Y[self.time])

    @property
    def u(self):
        return self._vector(self._U[self.time])

    def render(self, mode='plot'):
        if mode == 'print':
            print(self.y)
        if mode == 'plot':
            import matplotlib.pyplot as plt
            outputs = self._Y[:self.time + 1]
            for i in range(self.number_of_outputs):
                plt.subplot(self.number_of_outputs, 1, i + 1)
                plt.plot(outputs[:, i])
                plt.xlabel("k")
                plt.ylabel("y(k)" if self.number_of_outputs == 1 else "y%d(k)" % (i + 1))
            plt.suptitle("Output")
            plt.show()
        if mode == 'visual':
            print('Visualization is disabled for this model')


class DifferenceEquationPlant(DiscretePlant):
    """
    An input/output difference equation ``y(k+1) = f(y(k), ..., u(k), ...)``
    written with the time index of the book, which starts at ``k = 1``.

    Subclasses implement ``equation(k, y, u)``: ``y(d, i=0)`` is output ``i`` at
    time ``k - d`` and ``u(d, i=0)`` is input ``i`` at time ``k - d`` (zero
    before the first sample). ``INITIAL_OUTPUTS`` are y(1), y(2), ... and
    ``INITIAL_INPUTS`` are the matching u(1), u(2), ... for the controller.
    """

    INITIAL_OUTPUTS = (0.0,)
    INITIAL_INPUTS = None

    def __init__(self, initial_outputs=None):
        self.number_of_states = self.number_of_outputs
        self._initialize(history=self.INITIAL_OUTPUTS if initial_outputs is None else initial_outputs)

    def equation(self, k, y, u):
        raise NotImplementedError

    def _dynamics(self, k, states, inputs):
        def y(delay, i=0):
            return float(states[k - delay, i]) if delay <= k else 0.0

        def u(delay, i=0):
            return float(inputs[k - delay, i]) if delay <= k else 0.0

        try:
            return self.equation(k + 1, y, u)
        except OverflowError:
            raise FloatingPointError("the plant output diverged at time %d" % k) from None
