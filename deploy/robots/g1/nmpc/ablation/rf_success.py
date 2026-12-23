#!/usr/bin/env python3
"""Success count and mean RMS of one method / tag over random-forest layouts (same criteria as compare_random_forest).
    python3 rf_success.py METHOD TAG SEED [SEED ...]     e.g.  rf_success.py ours _p15dwz 1 2 3
Prints one line: "<successes> <mean RMS of the successful runs [m]> <n runs>"; per-run rows go to stderr."""
import os
import sys

os.environ["RF_TAG"] = sys.argv[2]
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import compare_random_forest as C  # noqa: E402

rows = [r for s in sys.argv[3:] if (r := C.run_row(int(s), sys.argv[1])) is not None]
for r in rows:
    print(f"s{r['seed']}: success {r['success']} rms {r['rms']:.3f} final {r['final']:.3f} true_clr {r['true_clr']:.3f} "
          f"stopped {r['stopped']} ended_early {r['passive']}", file=sys.stderr)
ok = [r for r in rows if r["success"]]
print(len(ok), (sum(r["rms"] for r in ok) / len(ok)) if ok else 9.9, len(rows))
