#!/usr/bin/env python3
"""check_board.py <name> <points.yaml>: the detector output must be 4 circle centres forming the
0.24 m square of the calibration board (4 sides ~0.24 m, 2 diagonals ~0.339 m)."""
import itertools, sys, yaml
import numpy as np
name, fn = sys.argv[1], sys.argv[2]
data = yaml.safe_load(open(fn))
if isinstance(data, dict):
    data = data.get("points", data)
P = np.array([[float(p["x"]), float(p["y"]), float(p["z"])] for p in data])
ok = P.shape == (4, 3) and np.all(np.isfinite(P))
if ok:
    d = sorted(np.linalg.norm(a - b) for a, b in itertools.combinations(P, 2))
    sides, diags = np.array(d[:4]), np.array(d[4:])
    ok = bool(np.all(abs(sides - 0.24) < 0.03) and np.all(abs(diags - 0.24 * 2 ** 0.5) < 0.04))
    print("[demo] %s: centroid (%.3f, %.3f, %.3f) m, sides %s m, diagonals %s m -> %s" % (
        name, *P.mean(0), np.round(sides, 3).tolist(), np.round(diags, 3).tolist(), "OK" if ok else "BAD"))
else:
    print("[demo] %s: expected 4 finite points, got %s" % (name, P.shape))
sys.exit(0 if ok else 1)
