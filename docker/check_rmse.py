#!/usr/bin/env python3
"""check_rmse.py <log> <name> "a to b=0.01525" ... : compare RMSE lines with README reference values."""
import re, sys
log = open(sys.argv[1]).read()
name = sys.argv[2]
got = {(m.group(1), m.group(2)): float(m.group(3))
       for m in re.finditer(r"RMSE\s+(\S+) to (\S+) =\s+([0-9.]+)", log)}
ok = bool(got)
for spec in sys.argv[3:]:
    pair, ref = spec.split("=")
    a, b = pair.split(" to ")
    ref = float(ref)
    v = got.get((a, b), got.get((b, a)))  # pair order differs between main.py and server.py
    good = v is not None and abs(v - ref) <= max(0.002, 0.05 * ref)
    ok &= good
    print("[demo] %-22s %-22s README %.5f  got %s  %s" % (name, a + "->" + b, ref,
          "%.5f" % v if v is not None else "missing", "OK" if good else "MISMATCH"))
if "Optimization terminated successfully" not in log:
    print("[demo] %s: optimizer did not report success" % name); ok = False
sys.exit(0 if ok else 1)
