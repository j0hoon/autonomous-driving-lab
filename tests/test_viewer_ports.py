"""Check that the code behind every viewer reproduces Python. Run: python tests/test_viewer_ports.py (needs Node.js).

Random algorithms are compared step by step by replaying the numbers that NumPy drew.
"""
import json
import pathlib
import re
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

ROOT = pathlib.Path(__file__).parents[1]
TOPICS = ["00_foundations/01_frenet", "00_foundations/02_least_squares_qp", "01_vehicle_models/01_kinematic_bicycle",
          "01_vehicle_models/02_dynamic_bicycle", "02_control/01_pid", "02_control/03_stanley", "02_control/04_lqr", "02_control/05_mpc",
          "03_planning/01_astar", "03_planning/02_hybrid_astar", "03_planning/03_rrt_star", "03_planning/04_frenet_lattice",
          "03_planning/05_path_optimization", "04_estimation/01_kalman_filter", "04_estimation/02_ekf_ukf",
          "04_estimation/03_particle_filter", "04_estimation/04_eskf",
          "02_control/07_safety_filter", "03_planning/07_speed_planning", "06_prediction/01_imm", "06_prediction/02_idm_mobil",
          "07_integration/01_full_stack"]
sys.path[:0] = [str(ROOT), *(str(ROOT / topic) for topic in TOPICS)]

from adlab import path as roads
from adlab.road import obstacle_road
from adlab.simulation import simulate
from adlab.tracking_env import TrackingEnv
from adlab.vehicle import State, VehicleParams
from adlab.world import two_walls

PARAMS, GOAL = VehicleParams(), (53.0, 34.0, 0.0)


class Recorder:
    """Wraps a NumPy generator and keeps every number it returns."""

    def __init__(self, seed):
        self.rng, self.stream = np.random.default_rng(seed), []

    def __getattr__(self, name):
        def draw(*args, **kwargs):
            values = getattr(self.rng, name)(*args, **kwargs)
            self.stream += np.ravel(values).tolist()
            return values
        return draw


def control(case):
    from lqr import LQR
    from mpc import MPC
    from pid import LateralPID
    from stanley import Stanley
    make = {"pid": lambda: LateralPID(*case["gains"]), "stanley": lambda: Stanley(PARAMS.wheelbase, *case["gains"]),
            "lqr": lambda: LQR(PARAMS, case["v"], case["gains"][0], r=case["gains"][1]),
            "mpc": lambda: MPC(PARAMS, case["v"], case["gains"][0], r=case["gains"][1], horizon=case.get("horizon", 30))}
    controller = make[case["name"]]()
    if case["name"] == "mpc":  # The default tolerance of OSQP would hide smaller differences.
        controller.solver.update_settings(eps_abs=1e-9, eps_rel=1e-9, max_iter=200_000)
    log = simulate(controller, getattr(roads, case["path"])(), State(y=case["y0"], v=case["v"]), PARAMS)
    return np.column_stack([log.x, log.y, log.yaw, log.steer, log.lateral_error, log.heading_error])


def lqr_gain(case):
    from lqr import LQR
    return LQR(PARAMS, case["v"], case["q"], r=case["r"]).gain


def stability_boundary(case):
    from adlab.stability import boundary, spectral_radius
    gain = {"pid": lambda x, k: ([x, k * 10.0, 0.0], 10.0), "stanley": lambda x, k: ([k / x, 1.0 + k * 2.7 / x, 0.0], x)}[case["name"]]
    ends = {"pid": (0.3, 0.0), "stanley": (0.1, 60.0)}[case["name"]]
    return [boundary(lambda k: spectral_radius(*gain(x, k), PARAMS) < 1.0, *ends, 1e-9) for x in case["values"]]


def shortest(case):
    from rrt_star import shortest_path
    return [shortest_path(two_walls(), (5.0, 5.0), goal) for goal in np.array(case["goals"])]


def frenet(case):
    from frenet import chord_projection, nearest_sample, newton_projection
    radius = case["radius"]
    s = np.arange(0.0, 100.0, case["spacing"])
    path = roads.Path(radius * np.sin(s / radius), radius * (1 - np.cos(s / radius)), s / radius, np.full_like(s, 1 / radius), s)
    return [[v for method in (nearest_sample, chord_projection, newton_projection) for v in method(path, *p)] for p in case["points"]]


def qp(case):
    from qp import projected_gradient
    c, s = np.cos(case["angle"]), np.sin(case["angle"])
    rotation = np.array([[c, -s], [s, c]])
    p = rotation @ np.diag([1.0, case["condition"]]) @ rotation.T
    return projected_gradient(p, -p @ np.array(case["center"]), -np.ones(2), np.ones(2), 300)


def integrate(case):
    import integrators
    poses = [np.zeros(3)]
    for _ in range(case["steps"]):
        poses.append(getattr(integrators, case["method"])(poses[-1], 10.0, np.arctan(2.7 / 25.0), 2.7, case["dt"]))
    return poses


def dynamic(case):
    import dynamic_bicycle as d
    tire = {"linear": d.linear_tire, "magic": d.magic_formula}[case["tire"]]
    return d.simulate(case["steer"], case["v"], d.DynamicParams(), tire, duration=3.0)[::100]


def astar(case):
    import astar as a
    result = a.astar(two_walls(), (5, 5), GOAL, case["size"], getattr(a, case["heuristic"]), case["weight"])
    if case["heuristic"] == "euclidean":  # Rounding decides the order of equal costs, so compare the cost and the effort only.
        return [[len(result.expanded), result.cost]]
    return [np.round(result.path.ravel() / case["size"]), np.round(result.expanded.ravel() / case["size"]), [result.cost]]


def hybrid(case):
    from hybrid_astar import hybrid_astar
    result = hybrid_astar(two_walls(), case["start"], GOAL, case["reverse"], case["aware"])
    return result and [result.poses.ravel(), [len(result.expanded), result.length]]


def rrt(case):
    import rrt_star
    recorder = Recorder(case["seed"])
    original, np.random.default_rng = np.random.default_rng, lambda seed: recorder
    try:
        result = rrt_star.rrt(two_walls(), (5.0, 5.0), GOAL, case["samples"], star=case["star"])
    finally:
        np.random.default_rng = original
    case["stream"] = recorder.stream
    return [result.nodes.ravel(), result.parents, np.where(np.isinf(result.history), -1.0, result.history)]


def lattice(case):
    from lattice import LatticePlanner, drive, evaluate
    road = obstacle_road()
    rows = drive(LatticePlanner(road, np.linspace(-4.0, 4.0, case["count"])), 170.0)
    return rows[::4, :3][:, 1:]  # s and d at every replan


def path_qp(case):
    from path_qp import corridor, solve
    road, s = obstacle_road(), np.arange(0.0, 170.0, 0.5)
    result = solve(np.zeros(len(s)), *corridor(road, s, case["sides"]), 0.5)
    return result and [result[0], [result[1]]]


def kalman(case):
    from kalman import constant_velocity, predict, update
    F, Q = constant_velocity(0.1, case["accelStd"])
    H, R, x, P, rows = np.array([[1.0, 0.0]]), np.array([[2.25]]), np.array([0.0, 10.0]), np.diag([1e-6, 1.0]), []
    for z in case["readings"]:
        x, P = predict(x, P, F, Q)
        gain = (P @ H.T / (H @ P @ H.T + R))[:, 0]
        x, P = update(x, P, np.array([z]), H, R)
        rows.append([*x, *P.ravel(), *gain])
    return rows


def nonlinear(case):
    from filters import EKF, UKF
    estimator, x, P, rows = {"ekf": EKF(), "ukf": UKF()}[case["name"]], np.array(case["x"]), np.array(case["P"]), []
    for k, z in enumerate(case["z"]):
        x, P = estimator.predict(x, P, np.array(case["u"][k]), 2.7, 0.1, np.array(case["inputCov"]))
        x, P = estimator.update(x, P, np.array(z), np.array(case["landmarks"][k % 3]), np.array(case["R"]))
        rows.append([*x, *P.ravel()])
    return rows


def particles(case):
    from particle_filter import ParticleFilter
    recorder, rows = Recorder(case["seed"]), []
    particle_filter = ParticleFilter(case["count"], case["low"], case["high"], recorder)
    for turn, ranges in zip(case["turns"], case["ranges"]):
        particle_filter.predict(1.5, turn, 0.1, np.deg2rad(1.0))
        particle_filter.update(np.array(ranges), np.array(case["landmarks"]), 0.5, case["outlierRate"])
        rows.append(particle_filter.estimate())
    case["stream"] = recorder.stream
    return rows


def eskf(case):
    from eskf import ESKF
    f, rows = ESKF(*(np.array(case[k]) for k in ("p", "v", "R", "cov"))), []
    for k, (a, w) in enumerate(zip(np.array(case["accel"]), np.array(case["gyro"]))):
        f.predict(a, w, 0.01)
        if (k + 1) % 100 == 0:
            f.update_position(np.array(case["gps"][(k + 1) // 100 - 1]), 1.0)
            rows.append([*f.p, *f.v, *f.R.ravel(), *f.ba, *f.bg, *np.diag(f.cov)])
    return rows


def load_run(topic):
    """Import a run.py under its own name; several topics have one."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(topic.replace("/", "_"), ROOT / topic / "run.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def imu_drive(case):
    p, v, _, accel, gyro = load_run("04_estimation/04_eskf").trajectory(20.0, case["curving"])
    return np.column_stack([p[:-1], v[:-1], accel, gyro])


def learned(case):
    """Log of the costs that Python measured while training; the viewer stores 16-bit weights."""
    text = (ROOT / "docs" / "js" / "policies.js").read_text(encoding="utf-8")
    run = json.loads(re.search(r"POLICIES = (.*);", text).group(1))[case["name"]]
    costs = dict(map(tuple, run["curve"]))
    return [[np.log(costs.get(s["steps"], np.nan))] for s in run["snapshots"]]


def lqr_cost(case):
    from adlab.tracking_env import OBS_SCALE, evaluate
    from lqr import LQR
    gain = LQR(PARAMS, 10.0, 1.0, 1.0, 10.0).gain
    return [evaluate(lambda obs: -(obs * OBS_SCALE) @ gain / PARAMS.max_steer)]


def make_cases():
    rng = np.random.default_rng(0)
    landmarks = [[20.0, 15.0], [45.0, -10.0], [60.0, 30.0]]
    triple = [[10.0, 5.0], [50.0, 10.0], [25.0, 35.0]]
    cases = [("control", dict(name=n, gains=g, path=p, y0=y0, v=v), control, 1e-5 if n == "mpc" else 1e-7)
             for n, g in [("pid", [0.4, 0.0, 0.24]), ("pid", [0.2, 0.05, 0.15]), ("stanley", [0.5]), ("stanley", [2.0]),
                          ("lqr", [1.0, 10.0]), ("lqr", [100.0, 1000.0]), ("mpc", [1.0, 10.0]), ("mpc", [10.0, 1.0])]
             for p, y0, v in [("lane_change", 0.0, 10.0), ("s_curve", 0.5, 10.0), ("arc", 0.0, 10.0), ("straight", 0.5, 15.0)]]
    cases += [("control", dict(name="mpc", gains=[10.0, 1.0], path="straight", y0=3.0, v=10.0, horizon=n), control, 1e-4) for n in (15, 30)]
    cases += [("lqrGain", dict(v=v, q=q, r=r), lqr_gain, 1e-8) for v in (5.0, 20.0) for q in (0.01, 100.0) for r in (0.01, 1000.0)]
    cases += [("boundary", dict(name=n, values=x), stability_boundary, 1e-7) for n, x in (("pid", [0.05, 0.2, 0.6]), ("stanley", [5.0, 15.0, 25.0]))]
    cases += [("shortest", dict(goals=[[53.0, 34.0], [30.0, 5.0], [10.0, 38.0]]), shortest, 1e-9)]
    points = lambda R: [[(R - d) * np.sin(s / R), R - (R - d) * np.cos(s / R)] for s, d in rng.uniform([10, -8], [60, 8], (50, 2))]
    cases += [("frenet", dict(radius=R, spacing=h, points=points(R)), frenet, 1e-9) for R in (20.0, 50.0) for h in (0.1, 2.0)]
    cases += [("qp", dict(condition=c, angle=a, center=m), qp, 1e-12) for c in (1.0, 10.0, 30.0) for a, m in ((0.6, [2.0, 1.2]), (1.2, [-0.5, 3.0]))]
    cases += [("integrate", dict(method=m, dt=dt, steps=60), integrate, 1e-11) for m in ("euler", "midpoint", "rk4") for dt in (0.05, 0.5)]
    cases += [("dynamic", dict(steer=s, v=v, tire=t), dynamic, 1e-10) for t in ("linear", "magic") for s, v in ((0.01, 30.0), (0.17, 15.0))]
    cases += [("astar", dict(size=h, heuristic=n, weight=w), astar, 1e-9) for h in (0.5, 1.0) for n, w in (("zero", 1.0), ("euclidean", 1.0), ("octile", 1.0), ("octile", 3.0))]
    cases += [("hybrid", dict(start=s, reverse=b, aware=a), hybrid, 1e-7)
              for s, b, a in (((5.0, 5.0, 0.0), True, True), ((12.0, 10.0, 0.0), False, True), ((5.0, 5.0, 1.0), False, False))]
    cases += [("rrt", dict(seed=s, samples=800, star=b), rrt, 1e-9) for s in (0, 1) for b in (True, False)]
    cases += [("lattice", dict(count=n), lattice, 1e-7) for n in (5, 33)]
    cases += [("pathQp", dict(sides=s), path_qp, 5e-3) for s in ((-1, 1, -1), (1, 1, -1), (-1, -1, -1), (1, -1, 1))]
    cases += [("kalman", dict(accelStd=a, readings=(np.cumsum(rng.normal(1.0, 0.1, 200)) + rng.normal(0, 1.5, 200)).tolist()), kalman, 1e-9) for a in (0.1, 1.0, 10.0)]
    inputs = np.column_stack([np.full(300, 3.0), np.deg2rad(8.0) * np.sin(0.03 * np.arange(300))])
    from filters import measure, motion
    truth, z = np.zeros(3), []
    for k, u in enumerate(inputs):
        truth = motion(truth, u, 2.7, 0.1)
        z.append((measure(truth, landmarks[k % 3]) + rng.normal(size=2) * [0.3, 0.035]).tolist())
    cases += [("nonlinear", dict(name=n, x=[2.0, -3.0, 0.3], P=np.diag([25.0, 25.0, 0.27]).tolist(), u=inputs.tolist(), z=z, landmarks=landmarks,
                                 inputCov=np.diag([0.09, 3e-4]).tolist(), R=np.diag([0.09, 1.2e-3]).tolist()), nonlinear, 1e-7) for n in ("ekf", "ukf")]
    turns, pose, ranges = 0.1 * np.sin(0.3 * np.arange(20)), np.array([20.0, 15.0, 0.2]), []
    for turn in turns:
        pose = pose + [1.5 * np.cos(pose[2] + turn / 2), 1.5 * np.sin(pose[2] + turn / 2), turn]
        ranges.append((np.hypot(*(np.array(triple) - pose[:2]).T) + rng.normal(0, 0.5, 3)).tolist())
    cases += [("particles", dict(seed=1, count=2000, low=[0.0, 0.0, -np.pi], high=[60.0, 40.0, np.pi], turns=turns.tolist(),
                                 ranges=ranges, landmarks=triple, outlierRate=o), particles, 1e-7) for o in (0.0, 0.1)]
    cases += [("eskf", dict(p=[1.0, -0.5, 0.2], v=[9.5, 0.3, 0.0], R=np.eye(3).tolist(), cov=np.diag(np.repeat([1, 0.25, 3e-3, 2.5e-3, 3e-6], 3)).tolist(),
                            accel=(rng.normal(0, 0.05, (2000, 3)) + [0.0, 1.0, 9.81]).tolist(), gyro=(rng.normal(0, 2e-3, (2000, 3)) + [0.0, 0.0, 0.1]).tolist(),
                            gps=rng.normal(0, 30.0, (20, 3)).tolist()), eskf, 1e-7)]
    cases += [("imuDrive", dict(curving=c), imu_drive, 1e-8) for c in (0.0, 1.0)]
    starts = TrackingEnv(200, 12345).x.tolist()
    cases += [("learned", dict(name=n, starts=starts), learned, 3e-3) for n in ("dqn", "ppo", "sac")]
    cases += traffic_cases(np.random.default_rng(7))
    return [*cases, ("lqrCost", dict(starts=starts), lqr_cost, 1e-6)]


def topic_run(topic):
    """The experiments of one topic; every topic calls its file run.py."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(topic.replace("/", "_"), ROOT / topic / "run.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def safety(case):
    from safety_filter import headway_barrier, rss_barrier
    run = topic_run("02_control/07_safety_filter")
    barrier = headway_barrier(case["headway"]) if case["headway"] else rss_barrier(case["delay"])
    return run.drive(case["gap"], case["v"], barrier, case["alpha"], run.cruise(case["cruise"]), case["vLead"], case["leadAccel"], case["delay"], 12.0)[1:].T


def speed_plan(case):
    from speed_planner import Blocked, corridor, search, smooth
    blocked = [Blocked(**one) for one in case["blocked"]]
    found = search(blocked, case["v"], 12.0)
    if found is None:
        return None
    plan = smooth(*corridor(blocked, found[1]), case["v"], 12.0, eps=1e-9)
    return [found[0], found[1], [found[2]], plan[0] if plan else [], [plan[1] if plan else -1.0]]


def imm(case):
    from imm import IMM
    one = IMM(np.array(case["x"]), np.diag([0.16, 0.16, 1.0, 1.0]), case["rates"], 0.3, 0.1, 0.4, case["change"])
    rows = []
    for z in case["z"]:
        x, P = one.step(np.array(z))
        rows.append(np.r_[x, P.ravel(), one.weights, one.forecast(2.0)])
    return rows


def ring(case):
    from idm import Driver
    x, v, _ = topic_run("06_prediction/02_idm_mobil").ring(22, 260.0, 200.0, Driver(accel=case["accel"]), 1.0)
    return [row for k in range(0, len(x), 200) for row in (x[k], v[k])]


def waves(case):
    from idm import critical_accel, wave_gain
    return [[wave_gain(v, 0.15), critical_accel(v)] for v in case["speeds"]]


def lanes(case):
    from idm import Driver
    from mobil import Changing, RingRoad
    road = RingRoad(900.0, case["x"], case["lane"], [15.0] * len(case["x"]), case["wanted"], Changing(case["politeness"]), Driver(accel=1.5))
    rows = []
    for _ in range(400):
        road.step(0.25)
        rows.append(np.r_[road.x, road.v, road.lane])
    return rows


def full_stack(case):
    import stack
    from functools import partial
    from world import busy_road, draw_noise
    stack.smooth = partial(stack.smooth, eps=1e-9)  # The closed loop would carry solver tolerance along for the whole drive.
    road, actors = busy_road(case["seed"])
    noise = draw_noise(case["seed"], len(actors))
    case.update({key: value.tolist() for key, value in noise.items()})
    case.update(walker=[actors[0].profile[2, 1], actors[0].profile[1, 0]], other=[actors[1].trigger, actors[1].profile[2, 1], actors[1].profile[2, 0]])
    rows = stack.drive(road, actors, stack.Settings(**case["settings"]), noise=noise, steps=case["steps"])
    return [np.r_[r["truth"], r["estimate"], r["v"], r["steer"], r["accel"], r["gap"]] for r in rows]


def traffic_cases(rng):
    cases = [("safety", dict(gap=g, v=v, headway=h, delay=d, alpha=a, cruise=v + 2.0, vLead=w, leadAccel=b), safety, 1e-7)
             for g, v, h, d, a, w, b in [(80.0, 20.0, 1.0, 0.0, 1.0, 0.0, 0.0), (80.0, 20.0, 0.0, 0.0, 1.0, 0.0, 0.0), (40.0, 25.0, 0.0, 0.5, 2.0, 25.0, -6.0), (30.0, 15.0, 1.5, 0.3, 0.5, 12.0, 0.0)]]
    for count in (1, 2, 3, 3, 4, 4):
        blocked = [dict(start=float(rng.uniform(1, 6)), end=0.0, low=float(rng.uniform(15, 80)), high=0.0, speed=float(rng.choice([0.0, 5.0]))) for _ in range(count)]
        for one in blocked:
            one.update(end=one["start"] + float(rng.uniform(0.5, 2.0)), high=one["low"] + float(rng.uniform(6, 10)))
        cases.append(("speedPlan", dict(blocked=blocked, v=float(rng.uniform(6, 15))), speed_plan, 2e-3))
    z = np.column_stack([np.arange(1, 121), 0.05 * np.maximum(np.arange(1, 121) - 60, 0) ** 1.5]) + rng.normal(0.0, 0.4, (120, 2))
    cases += [("imm", dict(x=[0.0, 0.0, 10.0, 0.0], rates=r, change=c, z=z.tolist()), imm, 1e-7) for r, c in [([0.0], 0.0), ([0.0, 0.4, -0.4], 0.02)]]
    cases += [("ring", dict(accel=a), ring, 1e-5) for a in (0.6, 2.5)] + [("waves", dict(speeds=[5.0, 10.0, 20.0]), waves, 1e-9)]
    cases += [("fullStack", dict(seed=s, settings=c, steps=700), full_stack, 1e-3) for s, c in
              [(1, {}), (5003, {}), (4, dict(localise="gps", smooth_frame=False)), (5, dict(predict=False)), (6, dict(commit=False, gps_std=1.0)), (7, dict(guard=False, shared=True))]]
    x = np.arange(24) * 37.5
    return cases + [("lanes", dict(x=x.tolist(), lane=[i % 2 for i in range(24)], wanted=np.where(rng.permutation(24) < 6, 18.0, 30.0).tolist(), politeness=p), lanes, 1e-5) for p in (0.0, 1.0)]


def run_python(item):
    """The case comes back too, because random algorithms add their stream to it."""
    name, case, reference, tolerance = item
    return case, reference(case)


def flat(value):
    return np.concatenate([np.ravel(np.asarray(part, dtype=float)) for part in value]) if value is not None else None


if __name__ == "__main__":
    items = make_cases()
    with ProcessPoolExecutor() as pool:
        references = list(pool.map(run_python, items))
    sent = json.dumps([[item[0], case] for item, (case, _) in zip(items, references)])
    answers = json.loads(subprocess.run(["node", str(ROOT / "tests" / "viewer_ports.js")], input=sent, check=True, capture_output=True, text=True).stdout)
    failed, worst = 0, {}
    for (name, case, _, tolerance), (_, python), answer in zip(items, references, answers):
        a, b = flat(python), flat(answer)
        if a is None or b is None or len(a) != len(b):
            gap = 0.0 if a is None and b is None else np.inf
        else:
            known = ~np.isnan(a)
            gap = float(np.max(np.abs(a[known] - b[known])))
        ok = gap <= tolerance
        failed += not ok
        label = f"{name} {case['name']}" if "name" in case else name
        count, most, _ = worst.get(label, (0, 0.0, 0.0))
        worst[label] = count + 1, max(most, gap), tolerance
        if not ok:
            print("FAIL", label, {k: v for k, v in case.items() if np.size(v) < 5}, f"differs by {gap:.1e}, allowed {tolerance:.0e}")
    for label, (count, most, tolerance) in worst.items():
        print(f"{label:18s} {count:2d} cases, largest difference {most:.0e} (allowed {tolerance:.0e})")
    print(f"{len(items) - failed}/{len(items)} cases agree")
    sys.exit(int(failed > 0))
