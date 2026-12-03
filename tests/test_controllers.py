"""The controllers against a literal transcription of the equations of the book."""
import numpy as np
import pytest

from mfac import MFACInterface
from mfac.controllers import (CompactFormDynamicLinearization as CFDL,
                              FullFormDynamicLinearization as FFDL,
                              PartialFormDynamicLinearization as PFDL)
from mfac.plants.mimo import Example52, Example53
from mfac.plants.siso import Example41, Example47, Model1

EPSILON = 1e-5


def transcription(plant, steps, ny, nu, eta, mu, rho, labda, f0, u0):
    """Eqs. (4.65)-(4.67) and (5.99)-(5.102), written without any shortcut."""
    p, m = plant.number_of_outputs, plant.number_of_inputs
    reference = np.reshape(plant.reference(steps), (steps + 1, p))
    columns = ny * p + nu * m
    lead = slice(ny * p, ny * p + m)
    initial = np.array(f0, dtype=float).reshape(p, columns)
    f = initial.copy()
    y = [np.ravel(plant.observe(1, full_state=False)[-1]).astype(float)]
    u = []

    def dy(k):
        return y[k] - y[k - 1] if k > 0 else np.zeros(p)

    def du(k):
        if k < 0:
            return np.zeros(m)
        return u[k] - (u[k - 1] if k > 0 else np.zeros(m))

    def regressor(k, current=None):
        parts = [dy(k - i) for i in range(ny)]
        parts += [current if i == 0 and current is not None else du(k - i) for i in range(nu)]
        return np.concatenate(parts)

    for k in range(steps):
        if k < len(u0):
            u.append(np.array(u0[k], dtype=float).reshape(m))
        else:
            h = regressor(k - 1)
            f = f + eta * np.outer(dy(k) - f @ h, h) / (mu + h @ h)
            if p == 1 and m == 1:
                if (np.linalg.norm(f) <= EPSILON or np.linalg.norm(h) <= EPSILON
                        or np.sign(f[0, lead.start]) != np.sign(initial[0, lead.start])):
                    f = initial.copy()
            else:
                for i in range(p):
                    for j in range(m):
                        value, start = f[i, lead.start + j], initial[i, lead.start + j]
                        changed = np.sign(value) != np.sign(start)
                        if p == 1 or i == j:
                            reset = changed or abs(value) < EPSILON
                        else:
                            reset = changed
                        if reset:
                            f[i, lead.start + j] = start
            z = regressor(k, current=np.zeros(m))
            block = f[:, lead]
            error = rho * (reference[k + 1] - y[k]) - f @ (rho * z)
            u.append((u[k - 1] if k > 0 else 0) + block.T @ error / (labda + np.linalg.norm(block, 2) ** 2))
        plant.step(u[k])
        y.append(np.ravel(plant.observe(1, full_state=False)[-1]).astype(float))
    return np.array(y), np.array(u)


CASES = [
    (Example41, CFDL, 0, 1, dict(eta=1, mu=1, rho=0.6, labda=2), [[2]]),
    (Model1, PFDL, 0, 3, dict(eta=0.5, mu=1, rho=0.5, labda=0.5), [[0.5, 0, 0]]),
    (Example47, FFDL, 1, 2, dict(eta=0.2, mu=1, rho=0.7, labda=7), [[-2, 0.5, 0.9]]),
    (Example53, PFDL, 0, 3, dict(eta=1, mu=1, rho=1.0, labda=22), [[-0.5, 1, -0.5, 0, 0, 0]]),
    (Example53, FFDL, 1, 1, dict(eta=1, mu=1, rho=1.0, labda=22), [[1, -0.5, 1]]),
    (Example52, CFDL, 0, 1, dict(eta=1, mu=1, rho=1.0, labda=0.5), [[0.5, 0], [0, 0.5]]),
    (Example52, FFDL, 2, 2, dict(eta=0.5, mu=1, rho=0.5, labda=1),
     [[0, 0, 0, 0, 0.5, 0, 0, 0], [0, 0, 0, 0, 0, 0.5, 0, 0]]),
]


def reference_of(plant_class, steps):
    if hasattr(plant_class, 'reference'):
        return plant_class
    # Model1 has no reference of its own
    return type('WithReference', (plant_class,), {'reference': staticmethod(
        lambda n: 0.5 + 0.5 * (-1.0) ** np.round(np.arange(n + 1) / 100))})


@pytest.mark.parametrize('plant_class, controller_class, ny, nu, settings, f0', CASES)
def test_matches_the_equations(plant_class, controller_class, ny, nu, settings, f0):
    steps = 600
    plant_class = reference_of(plant_class, steps)
    m = plant_class.number_of_inputs
    u0 = np.zeros((max(2, ny + 1, nu), m))
    expected_y, expected_u = transcription(plant_class(), steps, ny, nu, f0=f0, u0=u0, **settings)

    orders = {}
    if controller_class is PFDL:
        orders = dict(nu=nu)
    elif controller_class is FFDL:
        orders = dict(ny=ny, nu=nu)
    plant = plant_class()
    controller = controller_class(model=plant, iteration_function=lambda c: None,
                                  reference_output=plant.reference(steps), max_steps=steps,
                                  f0=f0, u0=u0, **orders, **settings).run()

    np.testing.assert_allclose(np.reshape(plant.Y, expected_y.shape), expected_y, atol=1e-8)
    np.testing.assert_allclose(np.reshape(controller.U, expected_u.shape), expected_u, atol=1e-8)


def simulate(controller_class, steps=300, **settings):
    plant = Model1()
    reference = np.ones(steps + 1)
    settings = dict(dict(eta=1, mu=1, rho=0.45, labda=1), **settings)
    controller = controller_class(model=plant, iteration_function=lambda c: None,
                                  reference_output=reference, max_steps=steps, **settings).run()
    return plant, controller


def test_special_cases_coincide():
    """Remark 4.9: FFDL(0, L) is PFDL(L) and PFDL(1) is CFDL."""
    cfdl = simulate(CFDL)[1].U
    np.testing.assert_allclose(simulate(PFDL, nu=1)[1].U, cfdl)
    np.testing.assert_allclose(simulate(FFDL, ny=0, nu=1)[1].U, cfdl)
    np.testing.assert_allclose(simulate(FFDL, ny=0, nu=3)[1].U, simulate(PFDL, nu=3)[1].U)


@pytest.mark.parametrize('controller_class', [CFDL, PFDL, FFDL])
def test_tracks_a_constant_and_can_run_twice(controller_class):
    plant, controller = simulate(controller_class)
    assert abs(plant.Y[-1] - 1) < 1e-3
    first = controller.U.copy()
    plant.reset()
    controller.run()
    np.testing.assert_array_equal(controller.U, first)
    assert len(controller.U) == len(controller.F) == len(controller.dU) == 300
    assert controller.u.shape == (1, 1)


def test_negative_process_gain():
    class Inverted(Model1):
        def _dynamics(self, k, states, inputs):
            return 0.5 * states[k] - 0.8 * inputs[k]

    plant = Inverted()
    CFDL(model=plant, iteration_function=lambda c: None, eta=1, mu=1, rho=0.6, labda=1,
         reference_output=np.ones(301), max_steps=300, f0=-0.5).run()
    assert abs(plant.Y[-1] - 1) < 1e-3


def test_arguments_are_validated_and_not_modified():
    f0 = np.array([[0.5]])
    simulate(CFDL, f0=f0)
    assert f0[0, 0] == 0.5
    for bad in (dict(mu=0), dict(f0=0), dict(rho=[1, 1]), dict(alpha=2)):
        with pytest.raises(ValueError):
            simulate(CFDL, **bad)
    with pytest.raises(ValueError):
        CFDL(Model1(), None, 1, 1, 1, 1, np.ones(10), max_steps=10)


def test_initializer_assigns_arguments():
    class Example(MFACInterface):
        @MFACInterface.initializer
        def __init__(self, a, b=2, c=3):
            pass

    example = Example(1, c=4)
    assert (example.a, example.b, example.c) == (1, 2, 4)


def test_reset_options():
    plant, printed = simulate(CFDL)
    held = simulate(CFDL, reset_on_small_input=False)[1]
    # at steady state the printed rule restores f(1); without it the estimate is kept
    assert printed.F[-1] == pytest.approx(0.5)
    assert held.F[-1] != pytest.approx(0.5)
    other = simulate(CFDL, f_reset=0.8)[1]
    assert other.F[-1] == pytest.approx(0.8)


def test_zero_couplings_are_only_estimated_on_request():
    def run(**settings):
        plant = Example52()
        return CFDL(model=plant, iteration_function=lambda c: None, eta=1, mu=1, rho=1, labda=0.5,
                    reference_output=plant.reference(100), max_steps=100, **settings).run().F[-1]

    assert run()[0, 1] == 0 and run()[1, 0] == 0
    assert run(coupling_reset=False)[1, 0] != 0
