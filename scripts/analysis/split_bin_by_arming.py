#!/usr/bin/env python3
"""Split an extracted flight-controller log that holds several flights into one file per flight.
ArduPilot (LOG_DISARMED = 0) logs only while armed, so one .bin can hold several flights.
usage: split_bin_by_arming.py <all_log.npz> [first_flight_number]
  -> t<N>_log.npz, t<N+1>_log.npz, ... in the current folder, one per armed period
     (each from 1 s before arming to 2 s after disarming; if the log starts already armed,
     the first flight starts at the beginning of the log). ORGN (EKF origin) is copied to every file.
Run extract_bin.py first: extract_bin.py <log.bin> all_log.npz"""
import ast, sys, numpy as np

src = np.load(sys.argv[1], allow_pickle=True)
first = int(sys.argv[2]) if len(sys.argv) > 2 else 1
t0 = min(src[k][0, 0] for k in src.files if k not in ("events", "msgs", "orgn") and src[k].ndim == 2 and len(src[k]))
arm = [(float(e[0]), ast.literal_eval(e[2])["ArmState"]) for e in src["events"] if e[1] == "ARM"]
periods, start = [], (t0 if arm and arm[0][1] == 0 else None)
for ts, state in arm:
    if state == 1: start = ts - 1.0
    elif start is not None: periods.append((start, ts + 2.0)); start = None
if start is not None: periods.append((start, np.inf))      # log ended while armed
if not periods: sys.exit("no ARM events found: nothing to split")

for i, (a, b) in enumerate(periods):
    out = {}
    for k in src.files:
        v = src[k]
        if k == "orgn": out[k] = v
        elif v.ndim >= 1 and len(v):
            tt = v[:, 0].astype(float); out[k] = v[(tt >= a) & (tt <= b)]
        else: out[k] = v
    name = f"t{first + i}_log.npz"; np.savez(name, **out)
    print(f"{name}: {a:.1f} .. {b:.1f}  ({(min(b, out['XKF1'][-1, 0]) - a) if len(out['XKF1']) else 0:.0f} s, "
          f"{len(out['XKF1'])} EKF rows)")
