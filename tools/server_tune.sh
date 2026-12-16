#!/usr/bin/env bash
# Full tuning pipeline for a many-core Linux box (used on the 40-thread mujoco1 server).
#   setsid nohup bash tools/server_tune.sh > logs/pipeline.log 2>&1 &
# Outputs: results/tuned_walk.json, results/tuned_stand.json, logs/*.log, logs/eval_*.log
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
W=${WORKERS:-$(( $(nproc) - 1 ))}
POP=${POP:-$W}
IT_WALK=${IT_WALK:-45}
IT_STAND=${IT_STAND:-45}
NRAND=${NRAND:-4}
export PYTHONPATH=.
mkdir -p results logs

echo "[$(date)] walk tuning: pop $POP workers $W iters $IT_WALK nrand $NRAND"
$PY tools/tune.py walk --iters "$IT_WALK" --pop "$POP" --workers "$W" --nrand "$NRAND" \
    --out results/tuned_walk.json > logs/walk.log 2>&1

$PY - <<'EOF'
import json
w = json.load(open("results/tuned_walk.json"))["params"]
json.dump(w, open("results/base_walk.json", "w"), indent=1)
json.dump({"rec_enable": 0.7}, open("results/start_stand.json", "w"))
EOF

echo "[$(date)] stand tuning (big pushes, recovery steps)"
$PY tools/tune.py stand --iters "$IT_STAND" --pop "$POP" --workers "$W" --nrand "$NRAND" --big \
    --base results/base_walk.json --start results/start_stand.json \
    --out results/tuned_stand.json > logs/stand.log 2>&1

echo "[$(date)] held-out evaluation"
$PY tools/eval_suite.py --params results/tuned_stand.json --rand 20 --level 0.6 --seed 4242 > logs/eval_l06.log 2>&1
$PY tools/eval_suite.py --params results/tuned_stand.json --rand 20 --level 1.0 --seed 4343 > logs/eval_l10.log 2>&1
echo "[$(date)] done"
touch results/DONE
