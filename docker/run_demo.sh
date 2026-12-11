#!/bin/bash
# Headless demo: random sphere+box worlds (nvblox TSDF, 10.4 m cube, 0.2 m voxels),
# RMP planner from (1,1,1) to (9,9,9), for each policy and obstacle count.
# policy 1 = GPU raycasting obstacle policy (paper), policy 0 = ESDF RMP baseline.
set -u
OBSTACLES=${OBSTACLES:-"50 100 200"}
N_RUNS=${N_RUNS:-10}
POLICIES=${POLICIES:-"1 0"}
OUT=${OUT:-/results}
BIN=/ws/devel/lib/rmpcpp_planner/rmpcpp_planner_runtest
mkdir -p "$OUT"
echo "[demo] GPU:"; nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader || { echo "[demo] no GPU visible"; echo "[demo] RESULT: FAIL"; exit 1; }
status=0
for p in $POLICIES; do
  for o in $OBSTACLES; do
    d="$OUT/policy${p}/obstacles${o}/"; w="$OUT/world/policy${p}/obstacles${o}/"
    mkdir -p "$d" "$w"
    echo "[demo] policy_type=$p obstacles=$o n_runs=$N_RUNS"
    "$BIN" --policy_type "$p" --obstacles "$o" --n_runs "$N_RUNS" --seed 0 --world_type 1 \
        --data_path "$d" --world_path "$w" --N_sqrt 32 --r 2.4 --dt 0.06 --v_rep_damp 1.2 \
        --trunc_dist 1.0 --metric 1 --terminate_upon_goal_reached 1 2>&1 \
      | grep -E "^(Success|Failure)|rror|Abort" ; rc=${PIPESTATUS[0]}
    [ "$rc" -ne 0 ] && { echo "[demo] runtest exited with $rc"; status=1; }
  done
done
N_RUNS=$N_RUNS python3 /opt/demo/summarize.py "$OUT" || status=1
exit $status
