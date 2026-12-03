"""Redraw the output plots shown in the README of the repository."""
import importlib
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

from run_all import EXAMPLES  # noqa: E402

FIGURES = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'figures')

if __name__ == '__main__':
    os.makedirs(FIGURES, exist_ok=True)
    for name in EXAMPLES:
        module = importlib.import_module('example_' + name)
        results = module.run()
        outputs = results[0].y.shape[1]
        figure, axes = plt.subplots(outputs, 1, figsize=(9, 2.8 * outputs), sharex=True, squeeze=False)
        for i, axis in enumerate(axes[:, 0]):
            axis.plot(results[0].yd[:, i], 'k--', linewidth=0.9, label='y*')
            for r in results:
                axis.plot(r.y[:, i], linewidth=0.9, label=r.label.replace('lambda', r'$\lambda$'))
            axis.set_ylabel('y' if outputs == 1 else 'y%d' % (i + 1))
            axis.grid(True, linestyle=':', alpha=0.6)
            axis.legend(loc='upper right', fontsize=8, ncol=3)
        axes[0, 0].set_title(module.TITLE)
        axes[-1, 0].set_xlabel('k')
        figure.tight_layout()
        figure.savefig(os.path.join(FIGURES, 'example_%s.png' % name), dpi=90)
        plt.close(figure)
