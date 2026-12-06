"""Measure real wall time from fresh geometry/IK through native PVA files.

This includes the Python/CSV/subprocess bridge, not scientific plotting or the
separate observational build used to export internal timing knots.
"""
import argparse
import csv
import json
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np
from prepare_inputs import BASE, Robot, prepare_case, save_csv


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", required=True, type=Path)
    parser.add_argument("--repetitions", type=int, default=3)
    parser.add_argument("--nodes", type=int, default=601)
    parser.add_argument("--toppra-nodes", type=int, default=1001)
    args = parser.parse_args()
    reference = json.loads((BASE/"curves_reference.json").read_text(encoding="utf-8"))
    limits_text = (BASE/"limits.json").read_text(encoding="utf-8")
    rows = []
    for record in reference["curves"]:
        key = record["id"].split("abb-cart-")[-1]
        for solver in ("project", "toppra"):
            for repetition in range(args.repetitions):
                with tempfile.TemporaryDirectory(prefix="irb2400-pipeline-") as temporary:
                    temporary = Path(temporary)
                    input_dir, output_dir = temporary/"input", temporary/"output"
                    input_dir.mkdir()
                    output_dir.mkdir()
                    begin = time.perf_counter()
                    robot = Robot()
                    model_done = time.perf_counter()
                    u, q, q1, q2, q3, p, phases, quality = prepare_case(robot, record, args.nodes)
                    preparation_done = time.perf_counter()
                    save_csv(input_dir/"joint_path.csv",
                             ["u"]+[prefix+str(j) for prefix in ("q", "qu", "quu", "quuu") for j in range(6)],
                             np.column_stack([u, q, q1, q2, q3]))
                    save_csv(input_dir/"cart_path.csv",
                             ["u"]+[prefix+str(j) for prefix in ("p", "pu", "puu", "puuu") for j in range(3)],
                             np.column_stack([u]+p))
                    (input_dir/"limits.json").write_text(limits_text, encoding="utf-8")
                    input_done = time.perf_counter()
                    command = [str(args.build/"benchmark"), "--input", str(input_dir),
                               "--output", str(output_dir), "--solver", solver,
                               "--repetitions", "1", "--warmups", "0",
                               "--nodes", str(args.toppra_nodes)]
                    completed = subprocess.run(command, capture_output=True, text=True, timeout=60)
                    finish = time.perf_counter()
                    timings_file = output_dir/"timings.csv"
                    native_rows = []
                    if timings_file.exists():
                        native_rows = list(csv.DictReader(timings_file.open(encoding="utf-8")))
                    measured = [r for r in native_rows
                                if r.get("phase", "measured") == "measured" and r.get("solver") == solver]
                    success = completed.returncode == 0 and bool(measured) and all(
                        r.get("ok", "0") in ("1", "true") for r in measured)
                    row = {"curve": key, "solver": solver, "run": repetition, "ok": int(success),
                           "model_load_ms": (model_done-begin)*1000,
                           "path_preparation_ms": (preparation_done-model_done)*1000,
                           "input_serialization_ms": (input_done-preparation_done)*1000,
                           "native_process_and_output_ms": (finish-input_done)*1000,
                           "actual_pipeline_ms": (finish-begin)*1000,
                           "max_fk_position_error_m": quality["max_fk_position_error_m"],
                           "detail": "" if success else (completed.stdout+completed.stderr)[-400:]}
                    rows.append(row)
                    print("{} {} pipeline {}/{}: {:.3f} ms ok={}".format(
                        key, solver, repetition+1, args.repetitions,
                        row["actual_pipeline_ms"], success), flush=True)
    destination = BASE/"actual_pipeline_timings.csv"
    with destination.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    if not all(r["ok"] for r in rows):
        raise SystemExit("Some pipeline trials failed; see actual_pipeline_timings.csv")


if __name__ == "__main__":
    main()
