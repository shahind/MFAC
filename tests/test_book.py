"""Closed-loop results of the examples, compared with the figures of the book."""
import importlib

import numpy as np
import pytest

from _common import tracking_error

# upper bounds of the mean absolute tracking error of every output
LIMITS = {
    '4_1': 0.08, '4_2': 0.45, '4_3': 0.20, '4_4': 0.55, '4_5': 0.03, '4_6': 1.0,
    '4_7': 0.09, '4_8': 0.20, '4_9': 0.09, '5_1': 0.09, '5_2': 0.02, '5_3': 0.06,
    '5_4': 1.8, '5_5': 0.06, '5_6': 0.65,
}


def run(name):
    return importlib.import_module('example_' + name).run()


@pytest.mark.parametrize('name', sorted(LIMITS))
def test_example_tracks(name):
    for result in run(name):
        assert np.isfinite(result.y).all()
        assert np.all(tracking_error(result) < LIMITS[name]), result.label


def test_figure_5_1_levels():
    """Steady inputs and final gains read from Figure 5.1."""
    result = run('5_1')[0]
    np.testing.assert_allclose(result.u[140], [-0.28, 1.51], atol=0.03)
    np.testing.assert_allclose(result.u[240], [1.49, 0.80], atol=0.03)
    np.testing.assert_allclose(result.f[-1, 0], [0.85, -0.34], atol=0.05)


def test_figure_4_4_input_range():
    """Figure 4.4(b): the input settles near +-53 after the structure change."""
    result = run('4_4')[0]
    assert result.u[270, 0] == pytest.approx(-53.5, abs=1.5)
    assert result.u[355, 0] == pytest.approx(53.5, abs=1.5)


def test_figure_4_5_input_levels():
    """Figure 4.5(b): the input alternates between about 0.45 and -0.40."""
    result = run('4_5')[0]
    assert result.u[120, 0] == pytest.approx(0.45, abs=0.02)
    assert result.u[170, 0] == pytest.approx(-0.40, abs=0.02)


def test_figure_4_7_pfdl_beats_cfdl():
    cfdl, pfdl = run('4_6')
    assert tracking_error(pfdl) < tracking_error(cfdl)
