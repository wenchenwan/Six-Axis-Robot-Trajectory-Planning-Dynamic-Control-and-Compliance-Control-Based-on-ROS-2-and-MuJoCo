"""Analyse the shared-path IRB2400 experiment, without changing solver outputs.

Usage: python analyze_results.py manifest.json [--output analysis]

The CSV time grid is 1 ms except for an optional shorter last interval.  TCP
derivatives use the common Cartesian path derivatives exported by the runner.
TOPPRA's segment-interior jerk is never treated as a bound on its acceleration
switches.  The separate acceleration-difference statistic includes connections
to stationary acceleration before and after the move, over one control tick.
"""

import argparse
import csv
import json
import re
import sys
from pathlib import Path
from time import perf_counter

import numpy as np


def _array(data, stem, count):
    names = [stem + str(i) for i in range(count)]
    if not all(name in data.dtype.names for name in names):
        raise ValueError("CSV missing columns: " + ", ".join(names))
    return np.column_stack([np.atleast_1d(data[name]) for name in names])


def resolve_csv(path):
    """Keep experiment archives runnable after lossless CSV compression."""
    path = Path(path)
    if path.exists():
        return path
    compressed = path.with_name(path.name + ".gz")
    return compressed if compressed.exists() else path


def _jsonable(value):
    if isinstance(value, np.ndarray):
        return [_jsonable(x) for x in value.tolist()]
    if isinstance(value, (np.floating, float)):
        return float(value) if np.isfinite(value) else None
    if isinstance(value, np.integer):
        return int(value)
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [_jsonable(x) for x in value]
    return value


def _integral(values, time):
    # Keep compatibility with the project's Python 3.8 / older NumPy runtime.
    return np.sum(.5 * (values[:-1] + values[1:]) * np.diff(time)[:, None], axis=0)


def _fraction_above(ratio, time, threshold):
    """Duration fraction under linear interpolation of sampled utilization."""
    lo, hi = ratio[:-1], ratio[1:]
    both = (lo >= threshold) & (hi >= threshold)
    crosses = (lo < threshold) != (hi < threshold)
    fraction = both.astype(float)
    denominator = np.abs(hi - lo)
    fraction[crosses] = ((np.maximum(lo, hi)[crosses] - threshold)
                         / denominator[crosses])
    return np.sum(fraction * np.diff(time)[:, None], axis=0) / (time[-1] - time[0])


def sampled_metrics(values, time, limits=None):
    values = np.asarray(values, dtype=float)
    if values.ndim == 1:
        values = values[:, None]
    if not np.isfinite(values).all():
        raise ValueError("Non-finite samples cannot support a utilization statistic")
    duration = time[-1] - time[0]
    magnitude = np.abs(values)
    result = {"peak_abs": magnitude.max(axis=0),
              "time_mean_abs": _integral(magnitude, time) / duration}
    if limits is not None:
        limits = np.broadcast_to(np.asarray(limits, dtype=float), (values.shape[1],))
        if not np.isfinite(limits).all() or np.any(limits <= 0):
            raise ValueError("Utilization limits must be finite and positive")
        ratio = magnitude / limits
        bottleneck = ratio.max(axis=1)[:, None]
        result.update(
            limits=limits,
            peak_utilization=ratio.max(axis=0),
            time_mean_utilization=_integral(ratio, time) / duration,
            time_fraction_ge_95pct=_fraction_above(ratio, time, .95),
            time_fraction_exceeding_limit=_fraction_above(ratio, time, 1. + 1e-8),
            bottleneck={
                "peak_utilization": float(bottleneck.max()),
                "time_mean_utilization": float(_integral(bottleneck, time)[0] / duration),
                "time_fraction_ge_95pct": float(_fraction_above(bottleneck, time, .95)[0]),
                "time_fraction_exceeding_limit": float(_fraction_above(bottleneck, time, 1. + 1e-8)[0]),
            })
    return result


def acceleration_difference(acceleration, time, tick=.001):
    """Finite 1-tick diagnostic, including acceleration=0 outside the move.

    It measures an acceleration change divided by its observation interval.
    It is not the classical jerk at an instantaneous acceleration jump.
    """
    extended_time = np.r_[time[0] - tick, time, time[-1] + tick]
    extended_acc = np.vstack((np.zeros(acceleration.shape[1]), acceleration,
                              np.zeros(acceleration.shape[1])))
    widths = np.diff(extended_time)
    values = np.diff(extended_acc, axis=0) / widths[:, None]
    return .5 * (extended_time[:-1] + extended_time[1:]), values, widths


def interval_metrics(values, widths, limits=None):
    magnitude = np.abs(values)
    result = {"peak_abs": magnitude.max(axis=0),
              "time_mean_abs": (magnitude * widths[:, None]).sum(axis=0) / widths.sum()}
    if limits is not None:
        ratio = magnitude / np.asarray(limits)
        bottleneck = ratio.max(axis=1)
        result.update(
            peak_utilization=ratio.max(axis=0),
            time_mean_utilization=(ratio * widths[:, None]).sum(axis=0) / widths.sum(),
            bottleneck={"peak_utilization": bottleneck.max(),
                        "time_mean_utilization": np.dot(bottleneck, widths) / widths.sum(),
                        "time_fraction_ge_95pct": np.dot(bottleneck >= .95, widths) / widths.sum(),
                        "time_fraction_exceeding_limit": np.dot(bottleneck > 1. + 1e-8, widths) / widths.sum()})
    return result


def cached_metric_benchmark(payload, repeats):
    """Time NumPy metrics only on cached arrays; no solver, I/O, FK or plots."""
    def one_pass():
        for key, stem in (("velocity", "dq"), ("acceleration", "ddq"), ("jerk", "jerk")):
            sampled_metrics(payload[stem], payload["time"], payload["joint_limits"].get(key))
        for key, stem in (("velocity", "tcp_v"), ("acceleration", "tcp_a"), ("jerk", "tcp_j")):
            limit = payload["cart_limits"].get(key)
            if limit is None and key == "jerk":
                limit = payload["cart_limits"].get("jerk_reference")
            sampled_metrics(np.linalg.norm(payload[stem], axis=1), payload["time"], limit)
        _, values, widths = acceleration_difference(payload["ddq"], payload["time"])
        interval_metrics(values, widths, payload["joint_limits"].get("jerk"))
        _, values, widths = acceleration_difference(payload["tcp_a"], payload["time"])
        interval_metrics(np.linalg.norm(values, axis=1)[:, None], widths,
                         payload["cart_limits"].get("jerk", payload["cart_limits"].get("jerk_reference")))
    one_pass()
    times = []
    for _ in range(repeats):
        start = perf_counter()
        one_pass()
        times.append((perf_counter() - start) * 1000)
    if not times:
        return {"count": 0, "scope": "disabled"}
    result = _time_record("", "", "cached_numpy_metrics_ms", times)
    result.pop("curve")
    result.pop("solver")
    result["scope"] = "one warmup excluded; cached arrays only, no sampling/solver/FK/CSV I/O/plotting"
    return result


def _limit_sets(manifest, case):
    limits = dict(manifest.get("limits", manifest.get("joint_limits", {})))
    limits.update(case.get("limits", {}))
    joint = limits.get("joint", limits)
    cart = dict(manifest.get("cartesian_limits", {}))
    cart.update(limits.get("cartesian", limits.get("tcp", {})))
    cart.update(case.get("cartesian_limits", {}))
    for key in ("velocity", "acceleration", "jerk", "jerk_reference"):
        if "tcp_" + key in limits:
            cart[key] = limits["tcp_" + key]
    scales = limits.get("scales", {})
    joint = dict(joint)
    for key in ("velocity", "acceleration", "jerk"):
        if key not in joint and "max_" + key in joint:
            joint[key] = np.asarray(joint["max_" + key], dtype=float) * scales.get(key, 1.)
    for key, native in (("velocity", "max_trans_vel"), ("acceleration", "max_trans_acc")):
        if key not in cart and native in cart:
            cart[key] = float(cart[native]) * scales.get(key, 1.)
    return joint, cart


def expand_cases(manifest):
    """Accept both the group manifest and an explicit list of trajectory CSVs."""
    cases = []
    for group in manifest["cases"]:
        if any(k in group for k in ("csv", "file", "trajectory_csv")):
            cases.append(group)
            continue
        folder = Path(group["output_dir"])
        for solver in ("project", "toppra"):
            cases.append({**group, "id": str(group["id"]) + "_" + solver,
                          "curve": group["id"], "solver": solver,
                          "csv": str(folder / (solver + "_trajectory.csv")),
                          "timing_knots_csv": str(folder / (solver + "_timing_knots.csv"))})
    return cases


def audit_acceleration_jumps(case, base):
    filename = case.get("timing_knots_csv")
    if not filename or not resolve_csv(base / filename).exists():
        return {"available": False}
    knots = np.genfromtxt(resolve_csv(base / filename), delimiter=",", names=True, encoding="utf-8-sig")
    jump = np.atleast_1d(knots["scalar_a_right"] - knots["scalar_a_left"])
    qprime, pu = _array(knots, "qprime", 6), _array(knots, "pu", 3)
    joint_jump, tcp_jump = qprime * jump[:, None], pu * jump[:, None]
    nonzero = np.max(np.abs(joint_jump), axis=1) > 1e-8
    return {"available": True, "node_count": len(jump), "nonzero_joint_acceleration_jump_count": int(nonzero.sum()),
            "peak_joint_acceleration_jump": np.max(np.abs(joint_jump), axis=0),
            "peak_tcp_acceleration_jump_norm": float(np.linalg.norm(tcp_jump, axis=1).max()),
            "global_classical_jerk_bounded": not bool(nonzero.any()),
            "jump_times_sec": np.atleast_1d(knots["time"])[nonzero],
            "basis": "both sides of all native timing nodes, including stationary endpoints; no sampling differentiation"}


def native_tcp_audit(model, payload):
    """Verify prescribed Cartesian derivatives against native Pinocchio FK/V/A."""
    if "__urdf__" in model:
        import pinocchio as p
        native = p.buildModelFromUrdf(str(model["__urdf__"]))
        data = native.createData()
        frame_id = native.getFrameId(model.get("__frame__", "tool0"))
        if frame_id >= native.nframes:
            raise ValueError("Requested TCP frame is absent from the model")
    else:
        sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src"))
        from kinematics import create_solver
        solver = create_solver(model, "pinocchio")
        backend, p = solver.backend, solver.backend.pin
        native, data, frame_id = backend.native, backend.data, backend.frame_id
    frame = p.ReferenceFrame.LOCAL_WORLD_ALIGNED
    errors = {"position_m": [], "linear_velocity_m_s": [], "linear_acceleration_m_s2": [],
              "angular_velocity_rad_s": [], "angular_acceleration_rad_s2": []}
    if "__rotation__" in model:
        errors["orientation_rad"] = []
    for q, dq, ddq, target_p, target_v, target_a in zip(payload["q"], payload["dq"], payload["ddq"],
                                                     payload["p"], payload["tcp_v"], payload["tcp_a"]):
        p.forwardKinematics(native, data, q, dq, ddq)
        p.updateFramePlacements(native, data)
        velocity = p.getFrameVelocity(native, data, frame_id, frame)
        acceleration = p.getFrameClassicalAcceleration(native, data, frame_id, frame)
        errors["position_m"].append(np.linalg.norm(data.oMf[frame_id].translation - target_p))
        errors["linear_velocity_m_s"].append(np.linalg.norm(velocity.linear - target_v))
        errors["linear_acceleration_m_s2"].append(np.linalg.norm(acceleration.linear - target_a))
        errors["angular_velocity_rad_s"].append(np.linalg.norm(velocity.angular))
        errors["angular_acceleration_rad_s2"].append(np.linalg.norm(acceleration.angular))
        if "__rotation__" in model:
            errors["orientation_rad"].append(np.linalg.norm(p.log3(np.asarray(model["__rotation__"]).T @ data.oMf[frame_id].rotation)))
    return {"available": True, "backend": "Pinocchio " + p.__version__, "samples": len(payload["time"]),
            "residuals": {key: {"peak": max(values), "rms": float(np.sqrt(np.mean(np.square(values))))}
                          for key, values in errors.items()},
            "scope": "actual interpolated joint trajectory versus prescribed Cartesian geometry; fixed tool0 endpoint"}


def load_case(manifest, case, base, payload_only=False):
    path = resolve_csv(base / case.get("csv", case.get("file", case.get("trajectory_csv", ""))))
    data = np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8-sig")
    time = np.atleast_1d(data["time"])
    if len(time) < 2 or not np.isfinite(time).all() or np.any(np.diff(time) <= 0):
        raise ValueError("Each case needs at least two strictly increasing finite times: " + str(path))
    if abs(time[0]) > 1e-10:
        raise ValueError("Trajectory time must begin at zero: " + str(path))
    widths = np.diff(time)
    if np.any(np.abs(widths[:-1] - .001) > 2e-9) or widths[-1] > .001 + 2e-9:
        raise ValueError("Expected 1 ms samples plus optional shorter final interval: " + str(path))
    q, dq, ddq, jerk = [_array(data, name, 6) for name in ("q", "dq", "ddq", "jerk")]
    p, pu, puu, puuu = [_array(data, name, 3) for name in ("p", "pu", "puu", "puuu")]
    v, a, j = [np.atleast_1d(data["scalar_" + name])[:, None] for name in ("v", "a", "j")]
    tcp_v = pu * v
    tcp_a = puu * v**2 + pu * a
    tcp_j = puuu * v**3 + 3 * puu * v * a + pu * j
    solver = str(case.get("solver", case.get("id", path.stem)))
    impulsive = bool(case.get("acceleration_discontinuous", "toppra" in solver.lower()))
    joint_limits, cart_limits = _limit_sets(manifest, case)
    fd_time, fd_joint, fd_widths = acceleration_difference(ddq, time)
    _, fd_tcp, _ = acceleration_difference(tcp_a, time)
    payload = dict(time=time, q=q, dq=dq, ddq=ddq, jerk=jerk, p=p, tcp_v=tcp_v, tcp_a=tcp_a,
                   tcp_j=tcp_j, fd_time=fd_time, fd_joint=fd_joint, fd_tcp=fd_tcp,
                   joint_limits=joint_limits, cart_limits=cart_limits, impulsive=impulsive)
    if payload_only:
        return payload
    fields = ("velocity", "acceleration", "jerk")
    joint = {key: sampled_metrics(values, time, joint_limits.get(key))
             for key, values in zip(fields, (dq, ddq, jerk))}
    joint["jerk"]["scope"] = ("segment-interior regular jerk; acceleration switches have impulses"
                                if impulsive else "analytic jerk samples; finite jump discontinuities allowed")
    joint["jerk"]["global_classical_jerk_bounded"] = not impulsive
    tcp = {}
    for key, values in zip(fields, (tcp_v, tcp_a, tcp_j)):
        norm = np.linalg.norm(values, axis=1)
        active_limit = cart_limits.get(key)
        if active_limit is None and key == "jerk":
            active_limit = cart_limits.get("jerk_reference")
        tcp[key] = sampled_metrics(norm, time, active_limit)
        tcp[key]["limit_is_constraint"] = key in cart_limits and cart_limits[key] is not None
        if key == "jerk":
            tcp[key]["scope"] = joint["jerk"]["scope"]
    finite_difference = {
        "scope": "acceleration differences over sample intervals, plus 1 ms stationary connections; not an analytic jerk bound",
        "observation_duration_sec": float(fd_widths.sum()),
        "joint": interval_metrics(fd_joint, fd_widths, joint_limits.get("jerk")),
        "tcp_translation_norm": interval_metrics(np.linalg.norm(fd_tcp, axis=1)[:, None], fd_widths,
                                                  cart_limits.get("jerk", cart_limits.get("jerk_reference"))),
        "initial_joint_acceleration_jump": ddq[0],
        "terminal_joint_acceleration_jump": -ddq[-1],
        "initial_tcp_acceleration_jump": tcp_a[0],
        "terminal_tcp_acceleration_jump": -tcp_a[-1],
    }
    result = {"id": case.get("id", path.stem), "curve": case.get("curve", case.get("group", "path")),
              "solver": solver, "csv": path.relative_to(base).as_posix(), "duration_sec": float(time[-1]),
              "sample_count": len(time), "joint": joint, "tcp_translation": tcp,
              "tcp_rotation": {"velocity_peak": 0., "acceleration_peak": 0., "jerk_peak": 0.,
                               "basis": "fixed orientation of the shared prescribed Cartesian geometry; not numerically differentiated FK"},
              "finite_difference_jerk": finite_difference,
              "acceleration_jump_audit": audit_acceleration_jumps(case, base),
              "sampled_path_length_m": float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()),
              "metrics_basis": "1 ms samples; trapezoidal time means; linear-interpolated threshold occupancy"}
    return result, payload


def timing_statistics(manifest, cases, base):
    rows = []
    timing_file = manifest.get("timings_csv")
    if timing_file:
        with (base / timing_file).open(encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
    preparation = {}
    for case in cases:
        if "output_dir" not in case:
            continue
        filename = base / case["output_dir"] / "timings.csv"
        if filename.exists():
            with filename.open(encoding="utf-8-sig", newline="") as stream:
                group_rows = list(csv.DictReader(stream))
            for row in group_rows:
                row["curve"] = str(case["id"])
            rows.extend(group_rows)
        preparation[str(case["id"])] = case.get("path_preparation_ms", [])
    # Warmup and failed solves must not silently enter performance summaries.
    rows = [r for r in rows if r.get("phase", "measured") == "measured"
            and str(r.get("ok", r.get("success", "1"))).lower() in ("1", "true", "yes")]
    records = []
    if rows:
        keys = [k for k in rows[0] if k.endswith("_ms")]
        for curve, solver in sorted({(r.get("curve", "path"), r.get("solver", "solver")) for r in rows}):
            selected = [r for r in rows if (r.get("curve", "path"), r.get("solver", "solver")) == (curve, solver)]
            for key in keys:
                values = [float(r[key]) for r in selected if r.get(key) not in (None, "")]
                if values:
                    records.append(_time_record(curve, solver, key, values))
            prep = np.atleast_1d(preparation.get(curve, [])).astype(float)
            if len(prep):
                records.append(_time_record(curve, solver, "path_ik_ms", prep))
                total = [float(r.get("total_ms", r.get("end_to_end_ms", "nan"))) for r in selected]
                total = np.asarray(total)
                if np.isfinite(total).all():
                    full = total + np.resize(prep, len(total))
                    item = _time_record(curve, solver, "assembled_pipeline_ms", full)
                    item["basis"] = "measured solver total plus measured shared path/IK preparation; paired cyclically if repeat counts differ"
                    records.append(item)
    for case in cases:
        timings = case.get("timings_ms", {})
        for stage, value in timings.items():
            if isinstance(value, dict):
                records.append({"curve": case.get("curve", "path"), "solver": case.get("solver", case.get("id")),
                                "stage": stage, **value})
            else:
                records.append(_time_record(case.get("curve", "path"), case.get("solver", case.get("id")),
                                            stage, np.atleast_1d(value)))
    actual_file = base / manifest.get("actual_pipeline_timings_csv", "actual_pipeline_timings.csv")
    if actual_file.exists():
        with actual_file.open(encoding="utf-8-sig", newline="") as stream:
            actual = [row for row in csv.DictReader(stream) if str(row.get("ok", "1")).lower() in ("1", "true", "yes")]
        if actual:
            for curve, solver in sorted({(r["curve"], r["solver"]) for r in actual}):
                selected = [r for r in actual if (r["curve"], r["solver"]) == (curve, solver)]
                for key in actual[0]:
                    if key.endswith("_ms"):
                        values = [float(r[key]) for r in selected if r.get(key) not in (None, "")]
                        if values:
                            record = _time_record(curve, solver, key, values)
                            record["source"] = actual_file.relative_to(base).as_posix()
                            record["basis"] = "direct wall-clock pipeline measurement" if key == "actual_pipeline_ms" else "phase of the direct pipeline measurement"
                            records.append(record)
    return records


def _time_record(curve, solver, stage, values):
    values = np.asarray(values, dtype=float)
    if not np.isfinite(values).all() or np.any(values < 0):
        raise ValueError("Timing measurements must be finite and nonnegative")
    return {"curve": curve, "solver": solver, "stage": stage, "count": len(values),
            "median_ms": float(np.median(values)), "p95_ms": float(np.percentile(values, 95)),
            "max_ms": float(values.max())}


def make_timing_plot(timings, output):
    """Refresh the computation figure without repeating trajectory analysis."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    preferred = ("core_ms", "total_ms", "actual_pipeline_ms")
    stages = [s for s in preferred if any(r["stage"] == s for r in timings)]
    if not stages:
        return
    plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": .25,
                         "savefig.dpi": 170, "pdf.fonttype": 42})
    columns = min(3, len(stages))
    rows = (len(stages) + columns - 1) // columns
    fig, axes = plt.subplots(rows, columns, figsize=(6 * columns, 3.7 * rows), squeeze=False)
    for ax, stage in zip(axes.flat, stages):
        records = [r for r in timings if r["stage"] == stage]
        labels = [str(r["curve"]) + " / " + str(r["solver"]) + " (n={})".format(r["count"]) for r in records]
        yy = np.arange(len(records))
        ax.barh(yy, [r["median_ms"] for r in records], color="#2369a0", label="median")
        ax.scatter([r["p95_ms"] for r in records], yy, marker="|", s=65, color="#d1742a", label="p95")
        ax.scatter([r["max_ms"] for r in records], yy, marker="x", s=20, color="#b8413b", label="max")
        ax.set_yticks(yy)
        ax.set_yticklabels(labels, fontsize=7)
        ax.set(xlabel="Wall time [ms]", title=stage)
        ax.legend(fontsize=7)
    for ax in list(axes.flat)[len(stages):]:
        ax.set_visible(False)
    fig.tight_layout()
    for extension in ("png", "pdf"):
        fig.savefig(output / ("computation_times." + extension), bbox_inches="tight", pad_inches=.35)
    plt.close(fig)


def make_plots(results, payloads, timings, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": .25,
                         "savefig.dpi": 170, "pdf.fonttype": 42})
    colors = ["#2369a0", "#d1742a", "#27805a", "#8c5aa4"]
    def save(fig, name):
        fig.savefig(output / (name + ".png"), bbox_inches="tight", pad_inches=.35)
        fig.savefig(output / (name + ".pdf"), bbox_inches="tight", pad_inches=.35)
        plt.close(fig)

    curves = list(dict.fromkeys(r["curve"] for r in results))
    fig = plt.figure(figsize=(max(6, 4 * len(curves)), 4))
    for i, curve in enumerate(curves):
        ax = fig.add_subplot(1, len(curves), i + 1, projection="3d")
        payload = payloads[next(j for j, r in enumerate(results) if r["curve"] == curve)]
        p = payload["p"] * 1000
        ax.plot(*p.T, color=colors[0], lw=1.1)
        ax.scatter(*p[0], color="#27805a", s=25, label="start")
        ax.scatter(*p[-1], color="#bd4238", marker="x", s=30, label="end")
        ax.set(xlabel="X [mm]", ylabel="Y [mm]", zlabel="Z [mm]", title=str(curve))
        span = np.maximum(np.ptp(p, axis=0), 1.)
        ax.set_box_aspect(span)
        ax.legend(fontsize=7)
    save(fig, "paths_3d")

    for result, payload in zip(results, payloads):
        time = payload["time"]
        fig, axes = plt.subplots(6, 3, figsize=(14, 12), sharex=True)
        for col, (key, stem, unit) in enumerate(zip(("velocity", "acceleration", "jerk"),
                                                   ("dq", "ddq", "jerk"),
                                                   ("rad/s", "rad/s²", "rad/s³"))):
            for axis in range(6):
                ax = axes[axis, col]
                ax.plot(time, payload[stem][:, axis], color=colors[0], lw=.75, zorder=3,
                        label="analytic / regular part" if key == "jerk" else key)
                if key == "jerk":
                    ax.plot(payload["fd_time"], payload["fd_joint"][:, axis], color=colors[1],
                            alpha=.4, lw=.5, ls="--", zorder=1, label="1 ms accel difference + rest")
                    if payload["impulsive"]:
                        ax.set_yscale("symlog", linthresh=1., linscale=1.)
                limits = payload["joint_limits"].get(key)
                if limits is not None:
                    for sign in (-1, 1):
                        ax.axhline(sign * np.asarray(limits)[axis], color="#b8413b", ls=":", lw=.8)
                ax.set_ylabel("J{} [{}]".format(axis + 1, unit))
                if axis == 0:
                    axis_note = " (symlog; linear |J|<=1)" if key == "jerk" and payload["impulsive"] else " (linear)" if key == "jerk" else ""
                    ax.set_title(key.capitalize() + axis_note)
                if axis == 5:
                    ax.set_xlabel("Time [s]")
        axes[0, 2].legend(fontsize=6)
        note = ("Acceleration jumps give impulsive jerk; jerk axes use symlog (linear within +/-1 rad/s³)"
                if payload["impulsive"] else "Jerk axes are linear; the TOPPRA figures use symlog")
        fig.suptitle("{} / {}\n{}".format(result["curve"], result["solver"], note), y=1.02, fontsize=11)
        fig.tight_layout()
        save(fig, re.sub(r"[^A-Za-z0-9_.-]", "_", str(result["id"])) + "_joint_vaj")

    for curve in curves:
        indices = [i for i, r in enumerate(results) if r["curve"] == curve]
        fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
        for j, i in enumerate(indices):
            result, payload = results[i], payloads[i]
            for k, stem in enumerate(("tcp_v", "tcp_a", "tcp_j")):
                axes[k].plot(payload["time"], np.linalg.norm(payload[stem], axis=1),
                             color=colors[j % len(colors)], lw=.9, zorder=3, label=result["solver"] + (" regular part" if k == 2 and payload["impulsive"] else ""))
            if payload["impulsive"]:
                axes[2].plot(payload["fd_time"], np.linalg.norm(payload["fd_tcp"], axis=1),
                             color=colors[j % len(colors)], ls="--", lw=.55, alpha=.4, zorder=1,
                             label=result["solver"] + " 1 ms accel difference + rest")
        for k, key in enumerate(("velocity", "acceleration", "jerk")):
            limit = payloads[indices[0]]["cart_limits"].get(key)
            reference = payloads[indices[0]]["cart_limits"].get("jerk_reference") if key == "jerk" else None
            if limit is not None or reference is not None:
                axes[k].axhline(limit if limit is not None else reference, color="#b8413b", ls=":", lw=1,
                               label="constraint" if limit is not None else "reference only")
            axes[k].set_ylabel("TCP {} [{}]".format(key, ("m/s", "m/s²", "m/s³")[k]))
            if key == "jerk":
                axes[k].set_yscale("symlog", linthresh=1., linscale=1.)
                axes[k].set_ylim(bottom=0.)
                axes[k].set_ylabel("TCP jerk [m/s³]\nsymlog; linear <=1")
            axes[k].legend(fontsize=7, ncol=2)
        axes[-1].set_xlabel("Time [s]")
        fig.suptitle(str(curve) + " / shared Cartesian geometry; angular V/A/J = 0")
        fig.tight_layout()
        save(fig, re.sub(r"[^A-Za-z0-9_.-]", "_", str(curve)) + "_tcp_vaj")

    fig, axes = plt.subplots(1, 3, figsize=(15, max(4, .4 * len(results))))
    labels = [str(r["curve"]) + " / " + r["solver"] for r in results]
    y = np.arange(len(results))
    for k, key in enumerate(("velocity", "acceleration", "jerk")):
        metrics = [r["joint"][key].get("bottleneck", {}) for r in results]
        for j, (field, label) in enumerate((("peak_utilization", "peak"),
                                           ("time_mean_utilization", "time mean"),
                                           ("time_fraction_ge_95pct", "time >=95%"))):
            axes[k].barh(y + (j - 1) * .24, [m.get(field, np.nan) for m in metrics],
                         height=.22, color=colors[j], label=label)
        axes[k].axvline(1, color="#b8413b", ls=":")
        axes[k].set_title(key + (" (regular part only for TOPPRA)" if key == "jerk" else ""))
        axes[k].set_yticks(y)
        axes[k].set_yticklabels(labels if k == 0 else [""] * len(labels))
        axes[k].set_xlabel("Fraction of limit / duration")
        axes[k].legend(fontsize=7)
    fig.tight_layout()
    save(fig, "joint_utilization")

    if timings:
        stages = [stage for stage in ("core_ms", "total_ms", "actual_pipeline_ms") if any(r["stage"] == stage for r in timings)]
        fig, axes = plt.subplots(1, len(stages), figsize=(max(7, 4 * len(stages)), max(4, .32 * len(results))), squeeze=False)
        for ax, stage in zip(axes[0], stages):
            records = [r for r in timings if r["stage"] == stage]
            labels = [str(r["curve"]) + " / " + str(r["solver"]) for r in records]
            yy = np.arange(len(records))
            ax.barh(yy, [r["median_ms"] for r in records], color=colors[0], label="median")
            ax.scatter([r["p95_ms"] for r in records], yy, marker="|", s=65, color=colors[1], label="p95")
            ax.scatter([r["max_ms"] for r in records], yy, marker="x", s=20, color="#b8413b", label="max")
            ax.set_yticks(yy)
            ax.set_yticklabels(labels, fontsize=7)
            ax.set(xlabel="Measured wall time [ms]", title=stage)
            ax.legend(fontsize=7)
        fig.tight_layout()
        save(fig, "computation_times")


def write_tables(results, timings, output):
    with (output / "joint_metrics.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["curve", "solver", "quantity", "joint", "peak_abs", "time_mean_abs",
                         "peak_utilization", "time_mean_utilization", "time_fraction_ge_95pct",
                         "time_fraction_exceeding_limit", "jerk_scope"])
        for result in results:
            for key, metrics in result["joint"].items():
                for axis in range(6):
                    values = [metrics.get(field, [None] * 6)[axis] for field in
                              ("peak_abs", "time_mean_abs", "peak_utilization", "time_mean_utilization",
                               "time_fraction_ge_95pct", "time_fraction_exceeding_limit")]
                    writer.writerow([result["curve"], result["solver"], key, axis + 1, *values,
                                     metrics.get("scope", "")])
    with (output / "computation_times.csv").open("w", encoding="utf-8", newline="") as stream:
        fields = ["curve", "solver", "stage", "count", "median_ms", "p95_ms", "max_ms"]
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(timings)
    lines = ["# Shared-path Cartesian timing comparison", "",
             "All means and occupancies are weighted by elapsed time. Metrics use 1 ms samples; these are not continuous-time certificates.", "",
             "TCP derivatives come from the common Cartesian geometry and the exported scalar time law. Fixed-orientation angular velocity, acceleration and jerk are zero by construction.", "",
             "TOPPRA jerk values describe the regular part inside segments. Acceleration switches, including connections to rest, create impulsive jerk. Finite acceleration differences over 1 ms are reported separately and do not bound those impulses.", "",
             "| Curve | Solver | Duration [s] | Joint V peak / mean | Joint A peak / mean | Joint regular J peak / mean |", "|---|---|---:|---:|---:|---:|"]
    for result in results:
        pairs = []
        for key in ("velocity", "acceleration", "jerk"):
            metric = result["joint"][key].get("bottleneck", {})
            pairs.append("{:.3f} / {:.3f}".format(metric.get("peak_utilization", np.nan), metric.get("time_mean_utilization", np.nan)))
        lines.append("| {} | {} | {:.6f} | {} |".format(result["curve"], result["solver"], result["duration_sec"], " | ".join(pairs)))
    lines.extend(["", "The mean above is mean_t(max_joint(abs(value)/limit)), rather than max_joint(mean_t(abs(value)/limit)). Per-axis values, >=95% occupancies and over-limit occupancies are in joint_metrics.csv and metrics.json.", "",
                  "Jerk without an active Cartesian jerk constraint is observation only. A common reference limit, when supplied, is explicitly marked as a reference in metrics.json.", ""])
    if timings:
        lines.extend(["The assembled_pipeline_ms statistic adds separately measured path/IK preparation and solver totals; it is an estimate assembled from independent measurements. actual_pipeline_ms, when present, is measured wall time of a complete pipeline run. Warmup and failed runs are excluded from timing summaries.", ""])
        lines.extend(["| Curve | Solver | Stage | N | Median [ms] | p95 [ms] | Max [ms] |", "|---|---|---|---:|---:|---:|---:|"])
        for record in timings:
            lines.append("| {curve} | {solver} | {stage} | {count} | {median_ms:.3f} | {p95_ms:.3f} | {max_ms:.3f} |".format(**record))
    (output / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main(argv=None):
    start = perf_counter()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--no-plots", action="store_true")
    parser.add_argument("--model-json", type=Path, help="normalized robot model for native Pinocchio TCP residual audit")
    parser.add_argument("--metric-repeats", type=int, default=20)
    parser.add_argument("--refresh-timings", action="store_true", help="reuse metrics.json; only refresh timing summaries and computation figure")
    parser.add_argument("--refresh-plots", action="store_true", help="reuse metrics.json and archived CSVs; only redraw figures, without native audit or metric repetitions")
    options = parser.parse_args(argv)
    manifest = json.loads(options.manifest.read_text(encoding="utf-8-sig"))
    base = options.manifest.resolve().parent
    output = options.output or base / "analysis"
    output.mkdir(parents=True, exist_ok=True)
    if options.refresh_plots:
        if options.refresh_timings or options.no_plots:
            parser.error("--refresh-plots cannot be combined with --refresh-timings or --no-plots")
        report = json.loads((output / "metrics.json").read_text(encoding="utf-8"))
        archived_cases = {case["id"]: case for case in expand_cases(manifest)}
        payloads = [load_case(manifest, archived_cases[result["id"]], base, payload_only=True)
                    for result in report["cases"]]
        make_plots(report["cases"], payloads, report["computation_times"], output)
        report.setdefault("analysis_runtime", {})["figure_refresh_ms"] = (perf_counter() - start) * 1000
        report["analysis_runtime"]["figure_refresh_scope"] = "archived CSV loading and figure rendering only; original measured metric/native audit/plot runtimes preserved"
        (output / "metrics.json").write_text(json.dumps(_jsonable(report), indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        print("Refreshed figures; " + str(output))
        return report
    if options.refresh_timings:
        report = json.loads((output / "metrics.json").read_text(encoding="utf-8"))
        filenames = {case["id"]: resolve_csv(base / case["csv"]).relative_to(base).as_posix()
                     for case in expand_cases(manifest)}
        for case in report["cases"]:
            if case["id"] in filenames:
                case["csv"] = filenames[case["id"]]
        timings = timing_statistics(manifest, manifest["cases"], base)
        report["computation_times"] = timings
        write_tables(report["cases"], timings, output)
        if not options.no_plots:
            make_timing_plot(timings, output)
        report.setdefault("analysis_runtime", {})["timing_refresh_ms"] = (perf_counter() - start) * 1000
        (output / "metrics.json").write_text(json.dumps(_jsonable(report), indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        print("Refreshed timing summaries; " + str(output))
        return report
    results, payloads, metric_times = [], [], []
    model_file = options.model_json or manifest.get("model_json", manifest.get("model_file"))
    model = None
    if model_file:
        model_file = Path(model_file)
        if not model_file.is_absolute():
            model_file = base / model_file
        model = json.loads(model_file.read_text(encoding="utf-8-sig"))
    elif manifest.get("model_urdf"):
        model = {"__urdf__": base / manifest["model_urdf"],
                 "__frame__": manifest.get("tcp_frame", "tool0")}
        if "fixed_rotation" in manifest:
            model["__rotation__"] = manifest["fixed_rotation"]
    for case in expand_cases(manifest):
        t0 = perf_counter()
        result, payload = load_case(manifest, case, base)
        result["analysis_csv_and_metrics_ms"] = (perf_counter() - t0) * 1000
        if model is not None:
            native_start = perf_counter()
            result["native_tcp_audit"] = native_tcp_audit(model, payload)
            result["native_tcp_audit"]["analysis_ms"] = (perf_counter() - native_start) * 1000
        else:
            result["native_tcp_audit"] = {"available": False, "reason": "No normalized model_json supplied in manifest or CLI"}
        result["cached_metrics_timing"] = cached_metric_benchmark(payload, options.metric_repeats)
        result["analysis_total_case_ms"] = (perf_counter() - t0) * 1000
        metric_times.append(result["analysis_csv_and_metrics_ms"])
        results.append(result)
        payloads.append(payload)
    timings = timing_statistics(manifest, manifest["cases"], base)
    plot_start = perf_counter()
    if not options.no_plots:
        make_plots(results, payloads, timings, output)
    plot_ms = (perf_counter() - plot_start) * 1000
    write_tables(results, timings, output)
    report = {"robot": manifest.get("robot", manifest.get("model_id", "ABB IRB2400")),
              "cases": results, "computation_times": timings,
              "analysis_runtime": {"case_metrics_ms": metric_times, "plot_generation_ms": plot_ms,
                                   "total_before_final_json_ms": (perf_counter() - start) * 1000,
                                   "scope": "analysis only; separate from planning and solver measurements"}}
    (output / "metrics.json").write_text(json.dumps(_jsonable(report), indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    print("Analysed {} cases; {}".format(len(results), output))
    return report


if __name__ == "__main__":
    main()
