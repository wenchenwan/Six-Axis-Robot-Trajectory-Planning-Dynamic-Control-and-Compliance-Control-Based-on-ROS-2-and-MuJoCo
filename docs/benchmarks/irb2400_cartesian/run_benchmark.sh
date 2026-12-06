#!/usr/bin/env bash
set -euo pipefail
# Run cases serially. Do not compile or run other measurements concurrently.
# Usage: run_benchmark.sh BUILD_DIR INPUT_DIR OUTPUT_DIR [REPETITIONS=10] [WARMUPS=2] [NODES=1001]
TASK_BUILD="${1:?Provide build directory}"
TASK_INPUT="${2:?Provide input directory}"
TASK_OUTPUT="${3:?Provide output directory}"
TASK_REPS="${4:-10}"
TASK_WARMUPS="${5:-2}"
TASK_NODES="${6:-1001}"
mkdir -p "$TASK_OUTPUT"
taskset -c 2 "$TASK_BUILD/benchmark" --input "$TASK_INPUT" --output "$TASK_OUTPUT" \
  --solver both --repetitions "$TASK_REPS" --warmups "$TASK_WARMUPS" --nodes "$TASK_NODES"
if [[ -f "$TASK_OUTPUT/project_native_samples.csv" ]]; then
  taskset -c 2 "$TASK_BUILD/benchmark_capture" --input "$TASK_INPUT" --output "$TASK_OUTPUT" \
    --solver project --repetitions 1 --warmups 0 --capture-export
fi
