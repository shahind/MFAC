# Examples of "Model Free Adaptive Control: Theory and Applications"

Zhongsheng Hou and Shangtai Jin, CRC Press, 2014. These scripts reproduce the
simulation examples of chapters 4 (SISO) and 5 (MISO and MIMO) with this library.
Install the library first (`pip install -e .` from the repository root), then:

```
python example_4_1.py                      # show the figure
python example_4_1.py --save figure.png    # save it
python run_all.py --save results           # all examples
python make_readme_figures.py              # redraw the plots of the main README
```

| Script | Book figure | Scheme | Plant |
|---|---|---|---|
| `example_4_1.py` - `example_4_3.py` | 4.1 - 4.3 | CFDL | `mfac.plants.siso.Example41` - `Example43` |
| `example_4_4.py` | 4.4 | PFDL | `Example44` |
| `example_4_5.py` | 4.5 and 4.6 | PFDL | `Example45` |
| `example_4_6.py` | 4.7 | CFDL and PFDL | `Example46` |
| `example_4_7.py` - `example_4_9.py` | 4.8 - 4.10 | FFDL | `Example47` - `Example49` |
| `example_5_1.py`, `example_5_2.py` | 5.1, 5.2 | CFDL | `mfac.plants.mimo.Example51`, `Example52` |
| `example_5_3.py` | 5.3 | PFDL | `Example53` |
| `example_5_4.py` | 5.4 | CFDL and PFDL | `Example54` |
| `example_5_5.py`, `example_5_6.py` | 5.5, 5.6 | FFDL | `Example53`, `Example54` |

Chapters 6 onwards (predictive control, iterative learning control and others)
use methods that the library does not implement yet.

## Agreement with the book

The curves were compared numerically with the data of the figures, read from the
vector graphics of the PDF. Mean absolute difference of the plotted signals,
relative to the range of each curve:

| Examples | Difference | Remarks |
|---|---|---|
| 4.1 - 4.3, 5.1, 5.3 | at most 0.35 % | practically identical |
| 4.4, 4.5, 4.6 (PFDL), 4.7, 4.8, 5.2, 5.5 | at most 0.6 % | 5.2 compared on the time axis of the figure |
| 4.9, 4.6 (CFDL) | at most 0.85 % | the CFDL start-up transient of Figure 4.7 differs |
| 5.4, 5.6 | about 1 - 4 % | same shape; large transients and bursts of the figures differ |

## Where the scripts differ from the printed text

The text of the book does not reproduce its own figures in the following places.
Each change was derived from the plotted data.

| Example | Printed | Used here |
|---|---|---|
| 4.1 - 4.3 | initial values y(1), y(2) | also y(3) = 0.5 |
| 4.1 - 4.6, 5.x | reference y*(k+1) | evaluated one step later (4.7 - 4.9: as printed) |
| 4.1 | a(k) = round(k/500); reference round(k/500) | a(k) = 1 + round(k/500); round(k/100) |
| 4.1, 4.2 | reset restores f(1) = 2 | restores 0.5 |
| 4.2 | first subsystem 1.1 u(k-1) | 1.2 u(k-1) |
| 4.2 - 4.5, 4.7, 4.8, 5.3 | reset when the input change is small, eq. (4.8) | not applied |
| 4.3 | reference 0.5 + 0.5 * 0.1^round(k/200) | (-1)^round(k/200) |
| 4.4 | plant term 0.7 sin(.) | 0.7 sin(.) cos(.) |
| 4.4 | eta = 0.5 | 0.75 |
| 4.5 | rho = 0.5 | 0.4 |
| 4.6 (CFDL) | lambda = 0.01, eta = rho = 0.5 (diverges) | eta = 0.2, rho = 0.3 |
| 4.7 | reference without (-1) up to step 490 | 0.4 (-1)^round(k/50) |
| 4.7 | lambda = 7, f(1) = [-2, 0.5, 0.9] | lambda = 8, [-2, 0.5, 0.2] |
| 4.8 | dead zone threshold 2; reference period 50 | 0.2; period 100 |
| 4.8 | lambda = 7, rho = 0.7 | lambda = 0.01, rho = 0.6 |
| 4.9 | rho = 0.7 | 0.6 |
| 5.2 | off-diagonals of F(1) are 0, reset on a sign change | 0.1, not reset |
| 5.4, 5.6 | denominator of y2 uses y1; term 1.4 u2(k) | uses y2; 1.4 u2(k-2) |
| 5.4, 5.6 | initial inputs 1 and 0 | zero |

The fitted values (4.4, 4.6 to 4.9) are the simplest ones found that follow the
figures; they are not necessarily unique.
