#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 2 || ! "$1" =~ ^(record|train|evaluate|all)$ ]]; then
    echo "Usage: $0 {record|train|evaluate|all} OUTPUT_DIR" >&2
    exit 2
fi

stage=$1
run_dir=$(realpath -m -- "$2")
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)
cd "$workspace"
if [[ -z "${PYTHON_BIN:-}" ]]; then
    if [[ -x .venv-training/bin/python ]]; then
        PYTHON_BIN="$workspace/.venv-training/bin/python"
    else
        PYTHON_BIN="$workspace/.venv-limm/bin/python"
    fi
fi
export PYTHONPATH="$workspace/src/predictor/training${PYTHONPATH:+:$PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
epochs=${EPOCHS:-24}
gp_samples=${GP_SAMPLES:-768}
data_seed=${DATA_SEED:-42}
model_seed=${MODEL_SEED:-42}
replay=${PREDICTOR_REPLAY:-"$workspace/build/predictor/predictor_replay"}
mkdir -p -- "$run_dir"

run() { "$PYTHON_BIN" -m uav_training "$@"; }

record() {
    run generate --generalization --data "$run_dir/data" --seed "$data_seed"
}

train_one() {
    local method=$1
    local extension=$2
    local model="$run_dir/models/$method.$extension"
    local temporary="$model.partial.$BASHPID"
    local log="$run_dir/logs/$method.log"
    if [[ -f "$model" ]]; then
        echo "Using existing $model"
        return
    fi
    {
        echo "method=$method epochs=$epochs max_samples=$gp_samples seed=$model_seed"
        run train "$method" --data "$run_dir/data" --output "$temporary" --replay "$replay" \
            --epochs "$epochs" --max-samples "$gp_samples" --seed "$model_seed" &&
            mv -- "$temporary" "$model"
    } >> "$log" 2>&1
}

train() {
    [[ -f "$run_dir/data/manifest.json" ]] || { echo "Record the dataset first" >&2; return 1; }
    [[ -x "$replay" ]] || { echo "Build the native replay executable first: $replay" >&2; return 1; }
    mkdir -p "$run_dir/models" "$run_dir/logs"
    train_one limm pt & local limm_pid=$!
    train_one gru pt & local gru_pid=$!
    train_one gpr gp & local gpr_pid=$!
    train_one dynamics_gp gp & local dynamics_gp_pid=$!
    local failed=0
    wait "$limm_pid" || failed=1
    wait "$gru_pid" || failed=1
    wait "$gpr_pid" || failed=1
    wait "$dynamics_gp_pid" || failed=1
    if [[ "$failed" != 0 ]]; then
        echo "Training failed. See $run_dir/logs" >&2
        return 1
    fi
}

evaluate() {
    local destination="$run_dir/evaluation"
    local temporary="$destination.partial.$BASHPID"
    [[ ! -e "$destination" ]] || { echo "Evaluation already exists: $destination" >&2; return 1; }
    run benchmark --data "$run_dir/data" --models "$run_dir/models" --replay "$replay" \
        --splits test ood unseen noise --artifacts "$temporary"
    mv -T -- "$temporary" "$destination"
}

case "$stage" in
    record) record ;;
    train) train ;;
    evaluate) evaluate ;;
    all) record; train; evaluate ;;
esac
