#!/bin/bash
# Replay several flights x settings variants x repeats, grade each, print one line per run.
# usage (from the replay working folder):
#   FLIGHTS="t1:../flight01/bag t2:../flight02/bag" VARIANTS="base C" REPS=3 [RATE=2.0] [ONE_WAY_FLIGHTS="t5"] \
#     run_matrix.sh | tee results.txt
# Each variant needs a cfg_<variant> folder (see make_variant.sh). Runs already in ./runs are reused.
HERE=$(cd "$(dirname "$0")" && pwd); source /opt/ros/jazzy/setup.bash
REPS=${REPS:-1}; tagrate=${RATE:+_rate$RATE}
for fb in $FLIGHTS; do t=${fb%%:*}; bag=${fb#*:}
  for v in $VARIANTS; do for i in $(seq 1 $REPS); do name=${v}${tagrate}_${t}_rep$i
    [ -d runs/$name/out ] || "$HERE/replay.sh" $name "$bag" cfg_$v >/dev/null 2>&1
    ow=; [[ " $ONE_WAY_FLIGHTS " == *" $t "* ]] && ow=1
    python3 "$HERE/grade.py" $name $t >/dev/null 2>&1 && ONE_WAY=$ow python3 "$HERE/metrics.py" $name $t \
      || echo "$name: grading failed (see runs/$name/*.log)"
  done; done
done
