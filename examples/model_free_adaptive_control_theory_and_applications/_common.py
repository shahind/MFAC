"""Helpers shared by the book examples."""
import argparse
from collections import namedtuple

import numpy as np

Result = namedtuple('Result', 'label y yd u f')


def simulate(plant, controller_class, label, steps, **settings):
    """
    Close the loop around ``plant`` and collect the signals of the figures.
    ``y`` and ``yd`` have shape (steps + 1, outputs), ``u`` (steps, inputs) and
    ``f`` (steps, outputs, length of the pseudo gradient).
    """
    reference = plant.reference(steps)
    controller = controller_class(model=plant,
                                  iteration_function=lambda c: None,
                                  reference_output=reference,
                                  max_steps=steps,
                                  u0=plant.INITIAL_INPUTS,
                                  **settings)
    controller.run()
    outputs = plant.number_of_outputs
    # y[k] is y(k+1) of the book while reference[k] is y*(k+1), defined one step ahead
    desired = np.reshape(reference, (steps + 1, outputs))
    return Result(label,
                  np.reshape(plant.Y, (steps + 1, outputs)),
                  desired,
                  np.reshape(controller.U, (steps, plant.number_of_inputs)),
                  np.reshape(controller.F, (steps, outputs, -1)))


def tracking_error(result, start=0, stop=None):
    """Mean absolute tracking error of every output over the samples [start, stop)."""
    return np.mean(np.abs(result.y[1:] - result.yd[1:])[start:stop], axis=0)


def plot(title, results):
    import matplotlib.pyplot as plt

    outputs = results[0].y.shape[1]
    figure, axes = plt.subplots(outputs + 2, 1, figsize=(10, 3 * (outputs + 2)), sharex=True)
    for i in range(outputs):
        axes[i].plot(results[0].yd[:, i], 'k', linewidth=0.8, label='y*')
        for r in results:
            axes[i].plot(r.y[:, i], linewidth=0.8, label='y ' + r.label)
        axes[i].set_ylabel('tracking performance' if outputs == 1 else 'y%d' % (i + 1))
    for r in results:
        for j in range(r.u.shape[1]):
            axes[outputs].plot(r.u[:, j], linewidth=0.8,
                               label=('u %s' if r.u.shape[1] == 1 else 'u%d %%s' % (j + 1)) % r.label)
        rows, length = r.f.shape[1:]
        for i in range(rows):
            for j in range(length):
                if np.any(r.f[:, i, j]):
                    axes[outputs + 1].plot(r.f[:, i, j], linewidth=0.8,
                                           label='f%d,%d %s' % (i + 1, j + 1, r.label))
    axes[outputs].set_ylabel('control input')
    axes[outputs + 1].set_ylabel('pseudo gradient estimate')
    axes[-1].set_xlabel('step')
    for axis in axes:
        axis.grid(True, linestyle='--', alpha=0.5)
        axis.legend(loc='upper right', fontsize=7, ncol=2)
    axes[0].set_title(title)
    figure.tight_layout()
    return figure


def main(title, run, argv=None):
    parser = argparse.ArgumentParser(description=title)
    parser.add_argument('--save', metavar='FILE', help='save the figure instead of showing it')
    arguments = parser.parse_args(argv)

    import matplotlib
    if arguments.save:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    results = run()
    for r in results:
        print('%s %s: mean |error| = %s' % (title, r.label, np.round(tracking_error(r), 4)))
    figure = plot(title, results)
    if arguments.save:
        figure.savefig(arguments.save, dpi=100)
    else:
        plt.show()
