"""Closed-loop results of the examples, compared with the figures of the book."""
import importlib

import numpy as np
import pytest

from _common import tracking_error

# upper bounds of the mean absolute tracking error of every output
LIMITS = {
    '4_1': 0.09, '4_2': 0.55, '4_3': 0.15, '4_4': 0.45, '4_5': 0.04, '4_6': 0.45,
    '4_7': 0.08, '4_8': 0.14, '4_9': 0.11, '5_1': 0.09, '5_2': 0.012, '5_3': 0.055,
    '5_4': 8.0, '5_5': 0.06, '5_6': 0.5,
}


def run(name):
    return importlib.import_module('example_' + name).run()


@pytest.mark.parametrize('name', sorted(LIMITS))
def test_example_tracks(name):
    for result in run(name):
        assert np.isfinite(result.y).all()
        assert np.all(tracking_error(result) < LIMITS[name]), result.label


# samples read from the vector graphics of the figures: (example, run, step, input, value, tolerance)
SAMPLES = [
    ('5_1', 0, 140, 0, -0.28, 0.03),
    ('5_1', 0, 140, 1, 1.51, 0.03),
    ('5_1', 0, 240, 0, 1.49, 0.03),
    ('4_4', 0, 270, 0, -53.5, 1.5),
    ('4_4', 0, 355, 0, 53.5, 1.5),
    ('4_5', 0, 120, 0, 0.45, 0.02),
    ('4_5', 0, 170, 0, -0.40, 0.02),
]


@pytest.mark.parametrize('name, index, step, channel, value, tolerance',
                         SAMPLES)
def test_figure_samples(name, index, step, channel, value, tolerance):
    assert run(name)[index].u[step, channel] == pytest.approx(value, abs=tolerance)


def test_figure_4_3_stays_below_two():
    """Figure 4.3(a): the output never exceeds 2 after the initial conditions."""
    for result in run('4_3'):
        assert result.y[3:].max() < 2


def test_figure_5_2_estimates():
    """Figure 5.2(d): final elements f12, f21 and f22."""
    f = run('5_2')[0].f[-1]
    np.testing.assert_allclose([f[0, 1], f[1, 0], f[1, 1]], [0.075, -0.074, 0.4], atol=0.008)


def test_figure_4_7_pfdl_beats_cfdl():
    cfdl, pfdl = run('4_6')
    assert tracking_error(pfdl) < tracking_error(cfdl)
