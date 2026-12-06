# Replay a recorded flight with different OpenVINS settings

Feeds the raw camera + IMU from a flight bag back through OpenVINS (on the PC or the Jetson), records
the new estimate, and grades it against the flight-controller log exactly like the live flight
(`scripts/analysis/analyze_flight.py`). Use it to test a settings change on real flights before
flying it, or to check whether a live result is repeatable.

Needs ROS 2 Jazzy, a built `ov_msckf` (default `~/ros2_ws/install/...`, override with `OV_BIN`), and
the flight already analysed once with `scripts/analysis/` (the replay reuses its `tN_bag.npz`,
`tN_log.npz`, `tN_series.npz`).

## Folder layout

```
flight_tests_<date>/
  flight03_141922/bag/      # recorded bag (folder with .db3 + metadata.yaml)
  analysis/                 # t3_bag.npz, t3_log.npz, t3_series.npz from scripts/analysis/
  replay/                   # run everything from here; results go to replay/runs/<name>/
```

## Steps (from `replay/`)

```bash
S=~/vps_uav_benchmarking/scripts/replay
$S/make_variant.sh cfg_base verbosity=DEBUG                    # the flown settings
$S/make_variant.sh cfg_C    verbosity=DEBUG fast_threshold=10  # one change to test

# one run
$S/replay.sh base_t3 ../flight03_141922/bag cfg_base
python3 $S/grade.py base_t3 t3      # error profile next to the original flight
python3 $S/metrics.py base_t3 t3    # one line: two-way, one-way, worst error

# a whole matrix (flights x variants x repeats), reusing runs that already exist
FLIGHTS="t1:../flight01_140500/bag t3:../flight03_141922/bag" VARIANTS="base C" REPS=3 \
  $S/run_matrix.sh | tee results.txt
```

| Script | What it does |
|---|---|
| `make_variant.sh <out> [key=value …]` | copies `config/` and changes lines of `estimator_config.yaml` |
| `replay.sh <name> <bag> <cfg>` | plays only the camera/IMU topics into OpenVINS on ROS domain 77 (localhost), records `/ov_msckf/poseimu` + `odomimu` |
| `grade.py <name> <tN>` | builds `runs/<name>/tNr_*.npz` and runs `analyze_flight.py` on them |
| `metrics.py <name> <tN>` | two-way (landing error / round trip), one-way (far-end error / distance), worst error; `ONE_WAY=1` for one-way-only flights |
| `run_matrix.sh` | the loop above; env `FLIGHTS`, `VARIANTS`, `REPS`, `RATE`, `ONE_WAY_FLIGHTS` |

Stress options for `replay.sh` / `run_matrix.sh`: `RATE=2.0` plays twice as fast (OpenVINS gets half
the time per frame, a rough stand-in for a slower computer); `CORES=0-1` limits OpenVINS to two CPUs.

## Reading the results

- Repeat each run 3 or more times: replays are not bit-identical (thread timing), so one run can mislead.
- A PC is much faster than the Jetson. A result that holds on the PC can still fail on the Jetson
  when it runs short of processing time; confirm important results by replaying on the Jetson itself.
- Change one setting at a time and accept it only if it is at least as good on every flight.
