"""Generate shared IRB2400 Cartesian paths and continuous-IK C3 joint splines."""
import argparse
import csv
import json
import platform
import time
from pathlib import Path

import numpy as np
import pinocchio as pin
from scipy.interpolate import BPoly, make_interp_spline
from scipy.optimize import least_squares

BASE = Path(__file__).resolve().parent
LABELS = {"trefoil": "空间三叶结", "conical": "变径爬升螺旋",
          "lissajous": "三维李萨如"}


def curve_values(record, u, order=0):
    """Exact derivatives of the original seed42 analytic geometry, in SI."""
    u = np.asarray(u, dtype=float)
    par = record["parameters"]
    w = 2 * np.pi
    key = record["id"].removeprefix("abb-cart-") if hasattr(str, "removeprefix") else record["id"][9:]
    if key == "trefoil":
        def trig(n, kind):
            arg = n * (par["phase"] + w*u) + order*np.pi/2
            return (n*w)**order * (np.cos(arg) if kind == "cos" else np.sin(arg))
        local = np.stack([
            par["major"]*trig(2, "cos") + .5*par["minor"]*(trig(5, "cos")+trig(1, "cos")),
            par["major"]*trig(2, "sin") + .5*par["minor"]*(trig(5, "sin")-trig(1, "sin")),
            par["height"]*trig(3, "sin")], axis=-1)
    elif key == "lissajous":
        local = np.stack([
            par["a"]*(2*w)**order*np.sin(2*(par["phase"]+w*u)+order*np.pi/2),
            par["b"]*(3*w)**order*np.sin(3*(par["phase"]+w*u)+par["y_phase"]+order*np.pi/2),
            par["c"]*(5*w)**order*np.sin(5*(par["phase"]+w*u)+par["z_phase"]+order*np.pi/2)], axis=-1)
    elif key == "conical":
        frequency = w*par["turns"]
        slope = par["end_radius"]-par["start_radius"]
        radius = par["start_radius"]+slope*u
        complex_value = radius*(1j*frequency)**order
        if order:
            complex_value = complex_value + order*slope*(1j*frequency)**(order-1)
        complex_value = complex_value*np.exp(1j*(frequency*u+par["phase"]))
        z = -par["climb"]*.24/w*w**order*np.sin(w*u+order*np.pi/2)
        if order == 0:
            z = z-par["climb"]*(u-.5)
        elif order == 1:
            z = z-par["climb"]
        local = np.stack([complex_value.real, complex_value.imag, z], axis=-1)
    else:
        raise ValueError(key)
    frame = record["frame"]
    basis = np.column_stack([frame["basis_u"], frame["basis_v"], frame["basis_normal"]])
    result = local @ basis.T
    if order == 0:
        result = result + np.asarray(frame["origin_m"])
    return result


class Robot:
    def __init__(self):
        self.urdf = BASE/"model/irb2400_12_155_kinematic.urdf"
        self.model = pin.buildModelFromUrdf(str(self.urdf))
        assert self.model.nq == self.model.nv == 6
        self.data = self.model.createData()
        self.frame = self.model.getFrameId("tool0")
        self.seed = np.array([0, .10, -.15, .12, .85, -.05])
        self.lower = self.model.lowerPositionLimit.copy()
        self.upper = self.model.upperPositionLimit.copy()
        self.rotation = self.pose(self.seed).rotation.copy()

    def pose(self, q):
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        return self.data.oMf[self.frame].copy()

    def inverse(self, position, initial):
        desired = pin.SE3(self.rotation, position)

        def error(q):
            current = self.pose(q)
            return pin.log6(current.actInv(desired)).vector.copy()

        def jacobian(q):
            current = self.pose(q)
            delta = current.actInv(desired)
            jac = pin.computeFrameJacobian(self.model, self.data, q, self.frame, pin.LOCAL)
            return -pin.Jlog6(delta.inverse()) @ jac

        q0 = np.clip(initial, self.lower+1e-7, self.upper-1e-7)
        sol = least_squares(error, q0, jac=jacobian,
                            bounds=(self.lower+1e-8, self.upper-1e-8),
                            ftol=1e-13, xtol=1e-13, gtol=1e-13, max_nfev=100)
        residual = error(sol.x)
        if np.linalg.norm(residual[:3]) > 2e-9 or np.linalg.norm(residual[3:]) > 2e-9:
            raise RuntimeError("IK failure: position={} residual={} q={}".format(
                position.tolist(), residual.tolist(), sol.x.tolist()))
        return sol.x, sol.nfev

    def derivatives(self, q, p1, p2):
        jac = pin.computeFrameJacobian(self.model, self.data, q, self.frame, pin.LOCAL_WORLD_ALIGNED)
        q1 = np.linalg.solve(jac, np.r_[p1, np.zeros(3)])
        pin.forwardKinematics(self.model, self.data, q, q1, np.zeros(6))
        pin.updateFramePlacements(self.model, self.data)
        bias = pin.getFrameClassicalAcceleration(
            self.model, self.data, self.frame, pin.LOCAL_WORLD_ALIGNED).vector.copy()
        q2 = np.linalg.solve(jac, np.r_[p2, np.zeros(3)]-bias)
        return q1, q2, np.linalg.svd(jac, compute_uv=False)[-1]


def prepare_case(robot, record, nodes):
    start = time.perf_counter()
    u = np.linspace(0, 1, nodes)
    p = [curve_values(record, u, k) for k in range(4)]
    geometry_done = time.perf_counter()
    q = np.zeros((nodes, 6))
    q1, q2 = q.copy(), q.copy()
    svd_min = float("inf")
    iterations = 0
    for i in range(nodes):
        initial = robot.seed if i == 0 else q[i-1] + q1[i-1]*(u[i]-u[i-1])
        q[i], count = robot.inverse(p[0][i], initial)
        q1[i], q2[i], smin = robot.derivatives(q[i], p[1][i], p[2][i])
        svd_min = min(svd_min, float(smin))
        iterations += count
    ik_done = time.perf_counter()
    # Differentiate exact Jacobian-based q_uu, rather than differencing IK positions.
    q3 = make_interp_spline(u, q2, k=5).derivative(1)(u)
    spline = BPoly.from_derivatives(u, [[q[i], q1[i], q2[i], q3[i]] for i in range(nodes)])
    check_u = np.linspace(0, 1, 2*nodes-1)
    actual = np.array([robot.pose(qv).translation for qv in spline(check_u)])
    p_error = np.linalg.norm(actual-curve_values(record, check_u), axis=1)
    r_error = max(float(np.linalg.norm(pin.log3(robot.rotation.T @ robot.pose(qv).rotation)))
                  for qv in spline(check_u))
    step = float(np.max(np.abs(np.diff(q, axis=0))))
    position_margin = float(min(np.min(q-robot.lower), np.min(robot.upper-q)))
    if np.max(p_error) > 5e-6 or r_error > 5e-5 or step > .1 or position_margin <= 0:
        raise RuntimeError("Joint spline residual/branch/position validation failed: {} {} {} {}".format(
            np.max(p_error), r_error, step, position_margin))
    finish = time.perf_counter()
    timing = {"geometry_ms": (geometry_done-start)*1000,
              "ik_and_derivatives_ms": (ik_done-geometry_done)*1000,
              "spline_validation_ms": (finish-ik_done)*1000,
              "path_preparation_ms": (finish-start)*1000}
    info = {"max_fk_position_error_m": float(np.max(p_error)),
            "max_fk_rotation_error_rad": r_error, "max_joint_node_step_rad": step,
            "min_joint_position_margin_rad": position_margin,
            "min_unscaled_jacobian_singular_value": svd_min,
            "ik_function_evaluations": int(iterations), "nodes": nodes,
            "path_length_m": float(np.trapz(np.linalg.norm(p[1], axis=1), u))}
    return u, q, q1, q2, q3, p, timing, info


def save_csv(path, names, values):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(names)
        writer.writerows(values)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--nodes", type=int, default=601)
    parser.add_argument("--repetitions", type=int, default=5)
    parser.add_argument("--curve", choices=list(LABELS))
    args = parser.parse_args()
    model_start = time.perf_counter()
    robot = Robot()
    model_ms = (time.perf_counter()-model_start)*1000
    source = json.loads((BASE/"model/source.json").read_text(encoding="utf-8"))
    reference = json.loads((BASE/"curves_reference.json").read_text(encoding="utf-8"))
    limits = {
        "joint": {
            "min_position": robot.lower.tolist(), "max_position": robot.upper.tolist(),
            "max_velocity": (robot.model.velocityLimit*.35).tolist(),
            "max_acceleration": [.9, .9, 1.1, 1.8, 1.8, 2.2],
            "max_jerk": [5, 5, 7, 10, 10, 13]},
        "cartesian": {"max_trans_vel": .25, "max_trans_acc": .8,
                      "max_rot_vel": 2.5, "max_rot_acc": 5, "jerk_reference": 5},
        "scales": {"velocity": 1, "acceleration": 1, "jerk": 1},
        "provenance": {
            "velocity": "0.35 times IRB2400 URDF velocity limits",
            "acceleration_jerk": "Existing ABB IRB1600_8_145 simulation engineering profile, reused explicitly; not IRB2400 manufacturer ratings",
            "cartesian": "Common task limits chosen for this experiment; TCP jerk reference is diagnostic only"}}
    (BASE/"limits.json").write_text(json.dumps(limits, indent=2)+"\n", encoding="utf-8")
    manifest = {"schema_version": 1, "experiment_date": "2026-12-07",
                "robot": "ABB IRB2400-12/1.55", "model_urdf": "model/irb2400_12_155_kinematic.urdf",
                "tcp_frame": "tool0", "units": "SI", "sample_period_s": .001,
                "fixed_rotation": robot.rotation.tolist(), "initial_ik_seed": robot.seed.tolist(),
                "model_load_ms": model_ms, "limits": limits,
                "environment": {"python": platform.python_version(), "pinocchio": pin.__version__},
                "geometry_notice": "Original seed42 shape, origin and basis preserved. Raw analytic parameter replaces only the old arc-length clock.",
                "cases": []}
    if args.curve and (BASE/"manifest.json").exists():
        prior = json.loads((BASE/"manifest.json").read_text(encoding="utf-8"))
        manifest["cases"] = [c for c in prior["cases"] if c["id"] != args.curve]
    for record in reference["curves"]:
        key = record["id"].split("abb-cart-")[-1]
        if args.curve and key != args.curve:
            continue
        timings = []
        for repetition in range(args.repetitions):
            values = prepare_case(robot, record, args.nodes)
            timings.append(values[-2])
            print("{} preparation {}/{}: {:.3f} ms".format(
                key, repetition+1, args.repetitions, values[-2]["path_preparation_ms"]), flush=True)
        u, q, q1, q2, q3, p, _, info = values
        directory = BASE/"inputs"/key
        directory.mkdir(parents=True, exist_ok=True)
        save_csv(directory/"joint_path.csv",
                 ["u"]+[prefix+str(j) for prefix in ("q", "qu", "quu", "quuu") for j in range(6)],
                 np.column_stack([u, q, q1, q2, q3]))
        save_csv(directory/"cart_path.csv",
                 ["u"]+[prefix+str(j) for prefix in ("p", "pu", "puu", "puuu") for j in range(3)],
                 np.column_stack([u]+p))
        (directory/"limits.json").write_text(json.dumps(limits, indent=2)+"\n", encoding="utf-8")
        case = {"id": key, "label": LABELS[key], "input_dir": "inputs/"+key,
                "output_dir": "results/"+key, "source_curve": record["id"],
                "seed": 42, "position_translation_m": [0, 0, 0],
                "scale": 1, "path_preparation_ms": [t["path_preparation_ms"] for t in timings],
                "preparation_phase_timings": timings, **info}
        manifest["cases"].append(case)
        (directory/"path_quality.json").write_text(
            json.dumps(case, indent=2, ensure_ascii=False)+"\n", encoding="utf-8")
    (BASE/"manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
