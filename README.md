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
MFAC needs Python 3.7 or newer. Install the current version from GitHub:
```
pip install git+https://github.com/shahind/MFAC.git@v1.0.1
```
The package on [PyPI](https://pypi.org/project/MFAC/) is still the older 0.1.17, which does not work on Python 3.11+ and does not include the plants, so use the command above for now.

To add it to a project, put this line in `requirements.txt`:
```
mfac @ git+https://github.com/shahind/MFAC.git@v1.0.1
```
To work on the library itself or run its examples:
```
git clone https://github.com/shahind/MFAC.git
cd MFAC
pip install -e ".[test]"
pytest tests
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
| `f_reset` | value restored by the reset mechanism (default `f0`) |
| `reset_on_small_input` | single loops: also reset when the input changes are below `epsilon` (default `True`, as printed) |
| `coupling_reset` | MIMO: reset off-diagonal estimates whose sign differs from `f0` (default `True`, as printed). Off-diagonals that start at zero then stay zero; give them non-zero values in `f0`, or pass `False`, to estimate couplings |

For multivariable plants the norm of the leading block in the control law is the spectral (induced 2-) norm.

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

# Examples

These are the simulation examples of Z. Hou and S. Jin, *Model Free Adaptive Control: Theory and Applications* (CRC Press, 2014), chapters 4 and 5, implemented with this library. In the plots, `y*` is the desired output. The equations below are the ones that reproduce the book's curves; where the printed text differs, the examples README says how.

Settings, usage and the places where the scripts differ from the printed text are described in the [examples README](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/README.md).

### Example 4.1: CFDL, time-varying structure

```math
y(k+1)=\begin{cases}\dfrac{y(k)}{1+y^2(k)}+u^3(k), & k\le 500\\[2ex]
\dfrac{y(k)y(k-1)y(k-2)u(k-1)\,(y(k-2)-1)+a(k)u(k)}{1+y^2(k-1)+y^2(k-2)}, & k>500\end{cases}
\qquad a(k)=1+\mathrm{round}(k/500)
```

![Output of example 4.1](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_4_1.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_4_1.py)

### Example 4.2: CFDL, non-minimum-phase system

```math
y(k+1)=\begin{cases}\dfrac{5y(k)y(k-1)}{1+y^2(k)+y^2(k-1)+y^2(k-2)}+u(k)+1.2u(k-1), & k\le 500\\[2ex]
\dfrac{2.5y(k)y(k-1)}{1+y^2(k)+y^2(k-1)}+1.2u(k)+1.4u(k-1)\\
\quad+\,0.7\sin\big(0.5(y(k)+y(k-1))\big)\cos\big(0.5(y(k)+y(k-1))\big), & k>500\end{cases}
```

![Output of example 4.2](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_4_2.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_4_2.py)

### Example 4.3: CFDL, time-varying delays

```math
y(k+1)=1.5y(k)-0.7y(k-1)+0.1\big(u(k-d)+b(k)\,u(k-d-1)\big)
```

The delay $d$ is 0, 2, 4, 6 and 8 in successive intervals of 200 steps, and $b(k)=0.1+0.1\,\mathrm{round}(k/100)$.

![Output of example 4.3](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_4_3.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_4_3.py)

### Example 4.4: PFDL, switching system

```math
y(k+1)=\begin{cases}\dfrac{2.5y(k)y(k-1)}{1+y^2(k)+y^2(k-1)}+0.7\sin\big(0.5(y(k)+y(k-1))\big)\cos\big(0.5(y(k)+y(k-1))\big)+1.4u(k-1)+1.2u(k), & k\le 200\\[2ex]
-0.1y(k)-0.2y(k-1)-0.3y(k-2)+0.1u(k)+0.02u(k-1)+0.03u(k-2), & k>200\end{cases}
```

![Output of example 4.4](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_4_4.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_4_4.py)

### Example 4.5: PFDL, time-varying parameter

```math
y(k+1)=\frac{y(k)y(k-1)y(k-2)u(k-1)\,(y(k)-1)+(1+a(k))\,u(k)}{1+y^2(k)+y^2(k-1)+y^2(k-2)}
```

Either $a(k)=1$, or $a(k)=0,1,2,3$ changing after steps 100, 300 and 500.

![Output of example 4.5, a(k) = 1](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_4_5.png)

![Output of example 4.5, varying a(k)](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_4_5_varying.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_4_5.py)

### Example 4.6: CFDL compared with PFDL

```math
y(k+1)=\begin{cases}\dfrac{2.5y(k)y(k-1)}{1+y^2(k)+y^2(k-1)}+1.2u(k)+0.09u(k)u(k-1)+1.6u(k-2)\\
\quad+\,0.7\sin\big(0.5(y(k)+y(k-1))\big)\cos\big(0.5(y(k)+y(k-1))\big), & k\le 400\\[2ex]
\dfrac{5y(k)y(k-1)}{1+y^2(k)+y^2(k-1)+y^2(k-2)}+u(k)+1.1u(k-1), & k>400\end{cases}
```

![Output of example 4.6](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_4_6.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_4_6.py)

### Example 4.7: FFDL, fast time-varying parameter

```math
y(k+1)=\frac{-0.9y(k)+(a(k)+1)\,u(k)}{1+y^2(k)},\qquad a(k)=4\,\mathrm{round}(k/100)+\sin(k/100)
```

![Output of example 4.7](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_4_7.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_4_7.py)

### Example 4.8: FFDL, input dead zone

```math
y(k+1)=1.6y(k)-0.63y(k-1)+u'(k)-0.5u'(k-1),\qquad
u'(k)=\begin{cases}0, & |u(k)|\le 0.2\\ u(k)-0.2\,\mathrm{sign}(u(k)), & |u(k)|>0.2\end{cases}
```

![Output of example 4.8](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_4_8.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_4_8.py)

### Example 4.9: FFDL, open-loop unstable system

```math
y(k+1)=\begin{cases}0.55y(k)+0.46y(k-1)+0.07y(k-2)+0.1u(k)+0.02u(k-1)+0.03u(k-2), & k\le 400\\
-0.1y(k)-0.2y(k-1)-0.3y(k-2)+0.1u(k)+0.02u(k-1)+0.03u(k-2), & k>400\end{cases}
```

![Output of example 4.9](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_4_9.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_4_9.py)

### Example 5.1: CFDL, two inputs and one output

```math
y(k+1)=\frac{5y(k)+2u_1(k)-3u_2^2(k)+2u_1^2(k)}{5+u_1(k)+5u_2(k)}
```

![Output of example 5.1](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_5_1.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_5_1.py)

### Example 5.2: CFDL, coupled MIMO system

```math
\begin{aligned}
x_{11}(k+1)&=\frac{x_{11}^2(k)}{1+x_{11}^2(k)}+0.3x_{12}(k)\\
x_{12}(k+1)&=\frac{x_{11}^2(k)}{1+x_{12}^2(k)+x_{21}^2(k)+x_{22}^2(k)}+a(k)u_1(k)\\
x_{21}(k+1)&=\frac{x_{21}^2(k)}{1+x_{21}^2(k)}+0.2x_{22}(k)\\
x_{22}(k+1)&=\frac{x_{21}^2(k)}{1+x_{11}^2(k)+x_{12}^2(k)+x_{22}^2(k)}+b(k)u_2(k)\\
y_1(k)&=x_{11}(k),\qquad y_2(k)=x_{21}(k)
\end{aligned}
```

$a(k)=1+0.1\sin(2\pi k/1500)$ and $b(k)=1+0.1\cos(2\pi k/1500)$.

![Output of example 5.2](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_5_2.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_5_2.py)

### Example 5.3: PFDL, two inputs and one output

```math
y(k+1)=y(k)u_1^2(k)+a(k)u_2(k)-b(k)u_1(k-1)y^2(k-1)+u_2^2(k-1)
```

$a(k)=\mathrm{round}(k/50)$ and $b(k)=\sin(k/100)$.

![Output of example 5.3](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_5_3.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_5_3.py)

### Example 5.4: CFDL compared with PFDL, coupled MIMO system

```math
\begin{aligned}
y_1(k+1)&=\frac{2.5y_1(k)y_1(k-1)+0.09u_1(k)u_1(k-1)}{1+y_1^2(k)+y_1^2(k-1)}+1.2u_1(k)+1.6u_1(k-2)+0.09u_1(k)u_2(k-1)\\
&\quad+0.5u_2(k)+0.7\sin\big(0.5(y_1(k)+y_1(k-1))\big)\cos\big(0.5(y_1(k)+y_1(k-1))\big)\\
y_2(k+1)&=\frac{5y_2(k)y_2(k-1)}{1+y_2^2(k)+y_2^2(k-1)+y_2^2(k-2)}+u_2(k)+1.1u_2(k-1)+1.4u_2(k-2)+0.5u_1(k)
\end{aligned}
```

The book prints $y_1$ in the denominator of $y_2$ and $1.4u_2(k)$. The axes are those of the book; the start-up spike of the CFDL run leaves them.

![Output of example 5.4](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_5_4.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_5_4.py)

### Example 5.5: FFDL, the plant of example 5.3

```math
y(k+1)=y(k)u_1^2(k)+a(k)u_2(k)-b(k)u_1(k-1)y^2(k-1)+u_2^2(k-1)
```

$a(k)=\mathrm{round}(k/50)$ and $b(k)=\sin(k/100)$.

![Output of example 5.5](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_5_5.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_5_5.py)

### Example 5.6: FFDL, the plant of example 5.4

```math
\begin{aligned}
y_1(k+1)&=\frac{2.5y_1(k)y_1(k-1)+0.09u_1(k)u_1(k-1)}{1+y_1^2(k)+y_1^2(k-1)}+1.2u_1(k)+1.6u_1(k-2)+0.09u_1(k)u_2(k-1)\\
&\quad+0.5u_2(k)+0.7\sin\big(0.5(y_1(k)+y_1(k-1))\big)\cos\big(0.5(y_1(k)+y_1(k-1))\big)\\
y_2(k+1)&=\frac{5y_2(k)y_2(k-1)}{1+y_2^2(k)+y_2^2(k-1)+y_2^2(k-2)}+u_2(k)+1.1u_2(k-1)+1.4u_2(k-2)+0.5u_1(k)
\end{aligned}
```

![Output of example 5.6](https://github.com/shahind/MFAC/raw/main/examples/model_free_adaptive_control_theory_and_applications/figures/example_5_6.png)

[Source](https://github.com/shahind/MFAC/blob/main/examples/model_free_adaptive_control_theory_and_applications/example_5_6.py)

# Using MFAC with AI agents
The repository contains a skill that teaches an AI agent to install this library, describe a plant, choose and tune a controller, and take precautions on real hardware:

| Agent | Skill file | Project folder | Folder for all your projects |
|---|---|---|---|
| Claude (Claude Code) | [`skills/claude/mfac-control/SKILL.md`](https://github.com/shahind/MFAC/blob/main/skills/claude/mfac-control/SKILL.md) | `.claude/skills/` | `~/.claude/skills/` |
| GPT (OpenAI Codex) | [`skills/gpt/mfac-control/SKILL.md`](https://github.com/shahind/MFAC/blob/main/skills/gpt/mfac-control/SKILL.md) | `.agents/skills/` | `~/.agents/skills/` |

Run the following in the root folder of your project. It installs the library and copies the skill. For all your projects, replace the destination with the folder in the last column.

**Claude, Windows PowerShell**
```powershell
pip install git+https://github.com/shahind/MFAC.git@v1.0.1
git clone --depth 1 https://github.com/shahind/MFAC.git "$env:TEMP\mfac-src"
New-Item -ItemType Directory -Force .claude\skills
Copy-Item -Recurse -Force "$env:TEMP\mfac-src\skills\claude\mfac-control" .claude\skills\
```
**Claude, Linux or macOS**
```bash
pip install git+https://github.com/shahind/MFAC.git@v1.0.1
git clone --depth 1 https://github.com/shahind/MFAC.git /tmp/mfac-src
mkdir -p .claude/skills
cp -r /tmp/mfac-src/skills/claude/mfac-control .claude/skills/
```
**GPT (Codex), Windows PowerShell**
```powershell
pip install git+https://github.com/shahind/MFAC.git@v1.0.1
git clone --depth 1 https://github.com/shahind/MFAC.git "$env:TEMP\mfac-src"
New-Item -ItemType Directory -Force .agents\skills
Copy-Item -Recurse -Force "$env:TEMP\mfac-src\skills\gpt\mfac-control" .agents\skills\
```
**GPT (Codex), Linux or macOS**
```bash
pip install git+https://github.com/shahind/MFAC.git@v1.0.1
git clone --depth 1 https://github.com/shahind/MFAC.git /tmp/mfac-src
mkdir -p .agents/skills
cp -r /tmp/mfac-src/skills/gpt/mfac-control .agents/skills/
```

If the temporary `mfac-src` folder already exists, delete it first. Restart the agent if the skill does not show up, then ask for what you need, for example: *"Use the mfac-control skill to control my tank model and tune it."* The skill is read automatically when a request matches it.

**Other assistants** (for example ChatGPT without Codex): attach the GPT `SKILL.md` to the conversation or add its text to the project or custom GPT instructions.

**An agent can also set itself up.** Give it this instruction:

> Install the MFAC library with `pip install git+https://github.com/shahind/MFAC.git@v1.0.1`, then read https://raw.githubusercontent.com/shahind/MFAC/main/skills/claude/mfac-control/SKILL.md, save it in this project's skill folder and follow it.

(GPT agents use `skills/gpt/` in that address.)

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
  version = {1.0.1},
  url     = {https://github.com/shahind/MFAC}
}
```
