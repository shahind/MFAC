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

| Script | Scheme | Plant | Figure |
|---|---|---|---|
| `example_4_1.py` - `example_4_3.py` | CFDL | `mfac.plants.siso.Example41` - `Example43` | 4.1 - 4.3 |
| `example_4_4.py`, `example_4_5.py` | PFDL | `Example44`, `Example45` | 4.4 - 4.6 |
| `example_4_6.py` | CFDL and PFDL | `Example46` | 4.7 |
| `example_4_7.py` - `example_4_9.py` | FFDL | `Example47` - `Example49` | 4.8 - 4.10 |
| `example_5_1.py`, `example_5_2.py` | CFDL | `mfac.plants.mimo.Example51`, `Example52` | 5.1, 5.2 |
| `example_5_3.py` | PFDL | `Example53` | 5.3 |
| `example_5_4.py` | CFDL and PFDL | `Example54` | 5.4 |
| `example_5_5.py`, `example_5_6.py` | FFDL | `Example53`, `Example54` | 5.5, 5.6 |

Chapters 6 onwards (predictive control, iterative learning control and others)
use methods that the library does not implement yet.

## Agreement with the book

The curves were compared with the printed figures by eye; a few values read from
Figures 4.4, 4.5 and 5.1 are checked in `tests/test_book.py`. Examples such as
4.4, 4.5, 4.9, 5.1, 5.2 and 5.3 are close to the figures, others agree mainly in
shape and range. In particular the estimates can differ in flat parts of the
reference, where the printed reset rule `|du(k-1)| <= 1e-5` returns them to their
initial value while several figures keep them constant. In example 5.4 the first
output is tracked loosely, and the large transients of Figure 5.4 do not appear.

## Where the scripts differ from the printed text

| Example | Printed | Used here | Reason |
|---|---|---|---|
| 4.1 | reference `(-1)^round(k/500)` | `round(k/100)` | Figure 4.1 |
| 4.3 | reference `0.5 + 0.5 * 0.1^round(k/200)` | `(-1)^round(k/200)` | Figure 4.3 |
| 4.6 | CFDL `lambda = 0.01` | `0.1` | the printed loop diverges after about 55 steps |
| 4.7 | reference without `(-1)` up to step 490 | `0.4 (-1)^round(k/50)` | Figure 4.8 |
| 4.8 | dead zone threshold `2` | `0.2` | matches the offset 0.2 and Figure 4.9 |
| 4.8 | reference period 50, then 100 | 100 throughout | Figure 4.9 |
| 4.8 | `lambda = 7` | `0.5` | 7 oscillates strongly; the input spikes of Figure 4.9 need a small weight |
| 5.4, 5.6 | denominator of `y2` uses `y1` | uses `y2` | the printed system diverges with every scheme |
