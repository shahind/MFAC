import numpy as np
import pytest

from mfac.plants import mimo, siso

PLANTS = [siso.Model1, siso.Wingerden, siso.MMC1DOF, mimo.Model1, mimo.Example54, siso.Example43]


@pytest.mark.parametrize('plant_class', PLANTS)
def test_predict_matches_step_and_reset_repeats(plant_class):
    plant = plant_class()
    inputs = np.random.default_rng(0).uniform(-0.1, 0.1, (1500, plant.number_of_inputs))
    for u in inputs[:20]:
        plant.step(u)
    before = np.array(plant.X)
    predicted = plant.predict(inputs[20:])
    np.testing.assert_array_equal(plant.X, before)
    for u in inputs[20:]:
        plant.step(u)
    np.testing.assert_allclose(predicted, plant.X[20:])
    assert len(plant.Y) == len(plant.U) == len(plant.X) == 1501
    first = np.array(plant.Y)
    plant.reset()
    for u in inputs:
        plant.step(u)
    np.testing.assert_array_equal(plant.Y, first)


def test_siso_model1_uses_the_previous_input():
    plant = siso.Model1()
    plant.step([1.0])
    plant.step([0.0])
    # y(2) = 0.6 y(1) - 0.1 y(0) + 1.2 g(0) - 0.1 g(u(0)), g(1) = 0.5
    assert plant.Y[1] == pytest.approx(0.6)
    assert plant.Y[2] == pytest.approx(0.6 * 0.6 - 0.1 * 0.5)


def test_mimo_model1_updates_all_states_simultaneously():
    initial = np.array([0.5, 0.1, 0.5, 0.1])
    plant = mimo.Model1(initial_state=initial)
    plant.step([0.0, 0.0])
    assert np.ravel(plant.x)[0] == pytest.approx(0.25 / 1.25 + 0.03)
    assert np.ravel(plant.x)[1] == pytest.approx(0.25 / (1 + 0.01 + 0.25 + 0.01))
    np.testing.assert_array_equal(initial, [0.5, 0.1, 0.5, 0.1])


def test_output_shapes():
    assert siso.Model1().Y.shape == (1,)
    assert mimo.Model1().Y.shape == (1, 2, 1)
    assert siso.Wingerden().X.shape == (1, 5)
