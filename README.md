# MFAC
<a><img align="right" src="https://img.shields.io/github/license/shahind/MFAC"/></a>
<a><img align="right" src="https://img.shields.io/pypi/v/MFAC"/></a>
<a><img align="right" src="https://img.shields.io/pypi/pyversions/MFAC"/></a>
<a><img align="right" src="https://img.shields.io/github/languages/code-size/shahind/MFAC?color=blueviolet"/></a>
<p align="center">
  <img src="https://github.com/shahind/MFAC/raw/main/logo.png" />
</p>
Model Free Adaptive Control Toolbox for Python

This project aims to provide a simple and fast python package for model-free adaptive control. The package includes compact form dynamic linearization (CFDL), partial form dynamic linearization (PFDL) and full form dynamic linearization (FFDL) model free adaptive control methods for SISO, MISO and MIMO systems.

## Installation
You can easily install MFAC Toolbox from PyPI:
```
pip install MFAC
```

## Simple Example
The following code controls a simple SISO system using the CFDL method (`examples/siso_cfdl_model1.py`):

```python
import numpy as np
import matplotlib.pyplot as plt
from mfac.plants.siso import Model1
from mfac.controllers import CompactFormDynamicLinearization

# define the model and set the initial values
model = Model1(initial_state=np.array([0]))

# desired output, at least max_steps + 1 samples
total_steps = 800
y_d = 0.5 + 0.5 * np.power(-1.0, np.round(np.arange(total_steps + 1) / 200))

# log function which will be run after each iteration
def log_function(cfdl):
    print('iteration: ', cfdl.iteration)

# define the controller
controller = CompactFormDynamicLinearization(model=model,
                                             iteration_function=log_function,
                                             reference_output=y_d,
                                             max_steps=total_steps,
                                             labda=1,
                                             eta=1,
                                             mu=1,
                                             rho=0.45,
                                             )

# run the simulation
controller.run()

# plot the output
fig, ax = plt.subplots()
ax.plot(model.Y)
ax.plot(y_d)
ax.set(xlabel='time (k)', ylabel='output (y)', title='system output')
ax.grid()
plt.show()
```
the output will be like:  
![img.png](https://github.com/shahind/MFAC/raw/main/img.png)

## Control schemes

| Class | Scheme | Pseudo gradient | Extra arguments |
|---|---|---|---|
| `CompactFormDynamicLinearization` | CFDL | multiplies `du(k)` | |
| `PartialFormDynamicLinearization` | PFDL | multiplies `du(k) ... du(k-nu+1)` | `nu` (default 2) |
| `FullFormDynamicLinearization` | FFDL | also multiplies `dy(k) ... dy(k-ny+1)` | `ny`, `nu` (default 1, 1) |

All three share the following arguments.

| Argument | Description |
|---|---|
| `model` | the plant |
| `iteration_function` | called with the controller after every step |
| `reference_output` | desired output, at least `max_steps + 1` samples; element `k + 1` is the target of step `k` |
| `max_steps` | number of simulation steps (default 1000) |
| `eta`, `mu` | step factor (0, 2] and weight (> 0) of the estimator |
| `rho` | step factor of the controller, a scalar or one value per block (`ny + nu`) |
| `labda` | weight on the input change |
| `f0` | initial estimate: scalar, (outputs x inputs) leading block, or full (outputs x length) matrix. Its sign is the assumed control direction, so use a negative value for a plant with negative gain |
| `epsilon` | reset threshold (default 1e-5) |
| `u0` | inputs applied before control starts (default zeros) |
| `b1`, `b2`, `alpha` | optional MIMO reset bounds: off-diagonal elements below `b1`, diagonal elements between `b2` and `alpha * b2` |

A MIMO example:

```python
import numpy as np
from mfac.plants.mimo import Example52
from mfac.controllers import FullFormDynamicLinearization

model = Example52()
controller = FullFormDynamicLinearization(model=model, iteration_function=lambda c: None,
                                          reference_output=Example52.reference(1500),
                                          max_steps=1500, eta=0.5, mu=1, rho=0.5, labda=1,
                                          ny=1, nu=2).run()
print(model.Y.shape, controller.U.shape, controller.F.shape)
```

# Components
To control a system using the current MFAC library, two major components are required; model and controller.
## Model
A model is simply a class with the following structure:

| Part | Variables/Methods | Description |
|:---:|:---:|:---:|
| Input | initial_state (array) | Initial position of the plant in state space |
| Parameters | number_of_inputs, number_of_states, number_of_outputs (int)<br>x, y, u (array)<br>X, Y, U (array)<br>time (int) | Dimensions of the plant<br>Current state, output and input<br>Their history during the simulation<br>Current time of the simulation (discrete) |
| Functions | reset()<br>step()<br>observe()<br>render()<br>predict() | Resets the plant<br>Applies an input, moves one step forward and returns the output<br>Returns the last samples of the state or output (`full_state`)<br>`print`, `plot` or `visual`<br>Predicts the state or output for a series of future inputs, without changing the plant |

A controller only needs `number_of_inputs`, `number_of_outputs`, `step()` and `observe()`. To write a new plant, subclass `mfac.plants.DiscretePlant` and implement `_dynamics`; the bookkeeping above is then provided.

## Controller
A controller has the following structure:

| Part | Variables/Methods | Description |
|:---:|:---:|:---:|
| Parameters | u, du, f<br>U, dU, F<br>iteration | Current input, input change and pseudo gradient<br>Their history, one sample per step<br>Current step |
| Functions | run()<br>reset() | Runs the simulation, calling `model.step()` and `iteration_function` at every step<br>Returns the controller to its initial state |

## Available models
- `mfac.plants.siso`: `Model1`, `Wingerden`, `MMC1DOF` (moving mass controlled bi-rotor, one axis), `Example41` - `Example49`
- `mfac.plants.mimo`: `Model1`, `Example51` - `Example54`

## Book examples
The simulation examples of chapters 4 and 5 of the reference book are implemented in [`examples/model_free_adaptive_control_theory_and_applications`](examples/model_free_adaptive_control_theory_and_applications), which also lists where they differ from the printed text.

# Upgrading from 0.1.x
- Results differ from 0.1.x: the estimator now divides by `mu + ||du||^2` (not `||u||^2`), the reset mechanism of the book replaces the former `+0.5` correction, and the dynamics of `siso.Model1` (previous input) and `mimo.Model1` (simultaneous state update, period 1500) were corrected.
- `FullFormDynamicLinearization` takes the same argument names as the other controllers.
- `controller.U`, `dU` and `F` now hold one row per step.

# Development
```
pip install -e ".[test]"
pytest tests
```
Releases are automatic: raise `version` in `setup.cfg` and push to `main`. GitHub Actions runs the tests and uploads the new version to [PyPI](https://pypi.org/project/MFAC/). This needs either a `PYPI_TOKEN` repository secret or a [trusted publisher](https://docs.pypi.org/trusted-publishers/) for the workflow `python-publish.yml`.

# References
The control schemes and the book examples follow:

> Z. Hou and S. Jin, *Model Free Adaptive Control: Theory and Applications*. CRC Press, 2014.

```bibtex
@book{hou2014model,
  author    = {Hou, Zhongsheng and Jin, Shangtai},
  title     = {Model Free Adaptive Control: Theory and Applications},
  publisher = {CRC Press},
  year      = {2014}
}
```

The `MMC1DOF` plant is based on:

> S. Darvishpoor, J. Roshanian and M. Tayefi, "A novel concept of VTOL bi-rotor UAV based on moving mass control", *Aerospace Science and Technology*, vol. 107, 106238, 2020. [doi:10.1016/j.ast.2020.106238](https://doi.org/10.1016/j.ast.2020.106238)

```bibtex
@article{darvishpoor2020novel,
  author  = {Darvishpoor, Shahin and Roshanian, Jafar and Tayefi, Morteza},
  title   = {A novel concept of {VTOL} bi-rotor {UAV} based on moving mass control},
  journal = {Aerospace Science and Technology},
  volume  = {107},
  pages   = {106238},
  year    = {2020},
  doi     = {10.1016/j.ast.2020.106238}
}
```

# Citing this library
If you use MFAC in your work, please cite it:

**MFAC: Model Free Adaptive Control Toolbox for Python**, Shahin Darvishpoor, <https://github.com/shahind/MFAC>

```bibtex
@software{darvishpoor_mfac,
  author  = {Darvishpoor, Shahin},
  title   = {{MFAC}: Model Free Adaptive Control Toolbox for Python},
  year    = {2026},
  version = {0.2.0},
  url     = {https://github.com/shahind/MFAC}
}
```
