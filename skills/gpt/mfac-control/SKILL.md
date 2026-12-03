---
name: mfac-control
description: Control or simulate a plant, process or robot axis with model-free adaptive control (CFDL, PFDL, FFDL) using the MFAC Python library. Use when the user wants a controller without a plant model, mentions MFAC or data-driven adaptive control, or wants to tune or compare such controllers on SISO or MIMO systems.
---

# Controlling plants with MFAC

MFAC (model-free adaptive control) computes a control input from measured inputs
and outputs only. No plant model is needed by the controller; a model is only
needed if you want to simulate the plant. The library is
<https://github.com/shahind/MFAC>.

## 1. Install

```
pip install git+https://github.com/shahind/MFAC.git@v1.0.1
```

Do not use `pip install MFAC`: the release on PyPI (0.1.17) is outdated, fails to
import on Python 3.11+ and does not contain the plants. Check the installation:

```
python -c "from mfac.controllers import FullFormDynamicLinearization; print('ok')"
```

If your environment has no network access (for example a hosted code sandbox), ask the user to upload the repository as an archive, unpack it and add its `src` folder to `sys.path`.

## 2. Gather the facts before writing code

Ask the user for anything you cannot find in their project.

| Question | Why it matters |
|---|---|
| How many inputs and outputs? | Use at least as many inputs as outputs |
| Sample period? | The controller works in samples, not seconds |
| Sign of the process gain: does a larger input raise the output? | The sign of `f0` must match it, per input |
| Actuator limits and safe output range? | The controller itself has no limits |
| Desired output over time? | Needed in advance as an array |
| Simulation or real hardware? | Hardware needs the precautions in section 7 |

## 3. Choose a controller

| Class (in `mfac.controllers`) | Use it | Extra arguments |
|---|---|---|
| `CompactFormDynamicLinearization` (CFDL) | first choice, simple plants | |
| `PartialFormDynamicLinearization` (PFDL) | input delays, non-minimum phase | `nu` = number of past input changes |
| `FullFormDynamicLinearization` (FFDL) | strong output dynamics | `ny`, `nu` |

Required arguments of all three:

| Argument | Meaning | Starting value |
|---|---|---|
| `model` | the plant object | |
| `iteration_function` | called as `f(controller)` after every step | `lambda c: None` |
| `eta` | estimator step factor, (0, 2] | 0.5 |
| `mu` | estimator weight, > 0 | 1 |
| `rho` | controller step factor, (0, 1]; scalar or one per block (`ny + nu`) | 0.5 |
| `labda` | penalty on input changes; larger is slower and safer. Note the spelling | 1 |
| `reference_output` | at least `max_steps + 1` samples; element `k + 1` is the target of step `k`; shape `(n,)` or `(n, outputs)` | |

Useful optional arguments: `max_steps` (1000), `f0` (initial gain estimate; its
sign is the control direction), `u0` (inputs of the first samples, shape
`(n, inputs)`, use the present operating input for a running process),
`epsilon`, `f_reset`, `reset_on_small_input`, `coupling_reset`, `b1`, `b2`,
`alpha`.

## 4. Describe a simulated plant

State-space form: subclass `DiscretePlant`.

```python
import numpy as np
from mfac.plants import DiscretePlant
from mfac.controllers import CompactFormDynamicLinearization


class Tank(DiscretePlant):
    number_of_inputs = 1
    number_of_states = 1
    number_of_outputs = 1

    def __init__(self, level=0.0):
        self._initialize([level])

    def _dynamics(self, k, states, inputs):
        # return the state at k + 1; states[i] and inputs[i] are valid for i <= k
        level, valve = states[k, 0], inputs[k, 0]
        return [level + 0.1 * (valve - 0.5 * level)]


steps = 500
reference = np.ones(steps + 1)
plant = Tank()
controller = CompactFormDynamicLinearization(
    model=plant, iteration_function=lambda c: None, reference_output=reference,
    max_steps=steps, eta=0.5, mu=1, rho=0.5, labda=0.1, f0=0.5)
controller.run()

error = np.abs(plant.Y[1:] - reference[1:])
assert np.isfinite(plant.Y).all()
print('final error', error[-1], 'largest input', np.abs(controller.U).max())
```

Override `_output(self, state)` if the output is not the first
`number_of_outputs` states. Difference equations `y(k+1) = f(y, u)` can instead
subclass `DifferenceEquationPlant` and implement `equation(self, k, y, u)`, where
`y(d, i)` and `u(d, i)` are output or input `i`, `d` samples ago.

Results: `plant.Y`, `plant.U` (history, `U[0]` is a placeholder), `controller.U`,
`controller.dU`, `controller.F` (gain estimates), one row per step. Arrays of
multivariable library plants are columns; use `np.reshape(plant.Y, (-1, outputs))`.

Ready-made plants for experiments are in `mfac.plants.siso` and
`mfac.plants.mimo`.

## 5. Tune

Always tune on a simulation, with a new plant object for every run.

```python
def evaluate(labda, rho):
    plant = Tank()
    try:
        c = CompactFormDynamicLinearization(
            model=plant, iteration_function=lambda c: None, reference_output=reference,
            max_steps=steps, eta=0.5, mu=1, rho=rho, labda=labda, f0=0.5).run()
    except FloatingPointError:
        return np.inf, np.inf
    if not np.isfinite(plant.Y).all():
        return np.inf, np.inf
    return np.mean(np.abs(plant.Y[1:] - reference[1:])), np.abs(c.dU).max()


results = sorted((evaluate(l, r) + (l, r)) for l in (0.01, 0.1, 1, 10) for r in (0.2, 0.5, 0.8))
for mean_error, largest_step, labda, rho in results[:3]:
    print('labda', labda, 'rho', rho, 'error', mean_error, 'largest input change', largest_step)
```

| Symptom | Try |
|---|---|
| Diverges at once | flip the sign of `f0`; increase `labda` |
| Oscillates or overshoots | increase `labda`, decrease `rho` |
| Too slow | decrease `labda`, increase `rho` |
| Good at first, poor after the plant changes | increase `eta`; try PFDL or FFDL |
| Oscillates with delay or inverse response | PFDL with `nu` 3 or more |

Prefer a setting with moderate input changes over the one with the smallest error.

## 6. Multivariable plants

`f0` is an `(outputs, inputs)` matrix with a non-zero diagonal (default
`0.5 * identity`). With the default `coupling_reset=True`, off-diagonal estimates
that start at zero stay zero. To estimate couplings give them small non-zero
values in `f0`, or pass `coupling_reset=False`.

## 7. Real hardware or an external process

Subclass `PlantInterface`. The controller only needs `number_of_inputs`,
`number_of_outputs`, `step(u)` and `observe(window, full_state)`.

```python
import time

import numpy as np
from mfac import PlantInterface


class DevicePlant(PlantInterface):
    number_of_inputs = 1
    number_of_outputs = 1

    def __init__(self, read, write, period, input_limits, output_limits):
        self.read, self.write, self.period = read, write, period
        self.input_limits, self.output_limits = input_limits, output_limits
        self.Y = [read()]

    def step(self, u):
        value = float(np.clip(np.asarray(u).item(), *self.input_limits))
        self.write(value)
        time.sleep(self.period)  # use the scheduler of the target system if it has one
        y = self.read()
        if not self.output_limits[0] <= y <= self.output_limits[1]:
            raise RuntimeError('output %r outside the safe range' % y)
        self.Y.append(y)
        return y

    def observe(self, window, full_state=True):
        return np.array(self.Y[-window:])
```

Then call `controller.run()` as usual, inside `try ... finally`, and put the
actuator into a safe state in `finally`. For several inputs or outputs, `u` is a
column matrix and `observe` returns an array of shape `(window, outputs)`.

Safety rules:

- Never drive real equipment without the explicit approval of the user for that run.
- Test the same code against a simulated `read`/`write` first.
- Clipping in `step` is not seen by the controller, whose internal input keeps
  accumulating while the actuator is saturated (wind-up). Keep the reference
  reachable, use a larger `labda`, and stop if the input stays at a limit.
- MFAC carries no stability guarantee for your plant with your settings.
  Independent safety limits must exist outside this software.

## 8. Report to the user

State the scheme and all parameter values, whether the run was simulated, the
tracking error, the largest input and input change, and any divergence, clipping
or limit violation. Show a plot of output against reference when possible.
