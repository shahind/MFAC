import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BOOK = os.path.join(ROOT, 'examples', 'model_free_adaptive_control_theory_and_applications')
sys.path[:0] = [os.path.join(ROOT, 'src'), BOOK]
