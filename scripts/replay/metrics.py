#!/usr/bin/env python3
"""One summary line for a graded replay: two-way (landing) and one-way (far end) horizontal error.
usage (from the replay working folder, after grade.py): metrics.py <run_name> <tN>
For a one-way-only flight pass ONE_WAY=1 (two-way is then n/a)."""
import sys, os, numpy as np
run, n = sys.argv[1], sys.argv[2]; D = os.path.join(os.getcwd(), "runs", run)
S = np.load(os.path.join(D, f"{n}r_series.npz")); t, pa, pr = S["t"], S["pa"][:, :2], S["pr"][:, :2]
g = np.arange(t[0], t[-1], 0.2); q = np.c_[np.interp(g, t, pr[:, 0]), np.interp(g, t, pr[:, 1])]
d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]; dist = np.interp(t, g, d)
e = np.linalg.norm(pa - pr, axis=1); far = np.argmax(np.hypot(*(pr - pr[0]).T))
two = f"{e[-1]:5.1f} m = {100*e[-1]/d[-1]:4.1f} %" if not os.environ.get("ONE_WAY") else "    n/a        "
print(f"{run:12s} two-way {two} | one-way {e[far]:5.1f} m = {100*e[far]/dist[far]:4.1f} % | worst {e.max():5.1f} m")
