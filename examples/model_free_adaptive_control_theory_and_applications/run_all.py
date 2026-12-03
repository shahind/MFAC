"""Run every example of the book and optionally save the figures."""
import argparse
import importlib
import os

import numpy as np

from _common import plot, tracking_error

EXAMPLES = ['4_%d' % i for i in range(1, 10)] + ['5_%d' % i for i in range(1, 7)]

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--save', metavar='DIRECTORY', help='save one figure per example')
    arguments = parser.parse_args()
    if arguments.save:
        import matplotlib
        matplotlib.use('Agg')
        os.makedirs(arguments.save, exist_ok=True)
    import matplotlib.pyplot as plt

    for name in EXAMPLES:
        module = importlib.import_module('example_' + name)
        results = module.run()
        for r in results:
            print('%s %-14s mean |error| = %s'
                  % (module.TITLE, r.label, np.round(tracking_error(r), 4)))
        figure = plot(module.TITLE, results)
        if arguments.save:
            figure.savefig(os.path.join(arguments.save, 'example_%s.png' % name), dpi=90)
            plt.close(figure)
    if not arguments.save:
        plt.show()
