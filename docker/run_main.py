#!/usr/bin/env python3
"""Run optimization/src/main.py headless: plt.show() saves every open figure to $FIG_PREFIX_<n>.png."""
import os, runpy, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

prefix = os.environ.get("FIG_PREFIX", "/out/figure")

def _show(*a, **k):
    for i, num in enumerate(plt.get_fignums()):
        fn = "%s_%d.png" % (prefix, i + 1)
        plt.figure(num).savefig(fn, dpi=100)
        print("[demo] figure saved: %s" % fn)

plt.show = _show
script = sys.argv[1]
sys.argv = sys.argv[1:]
sys.path.insert(0, os.path.dirname(os.path.abspath(script)))
runpy.run_path(script, run_name="__main__")
