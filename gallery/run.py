"""One small animation per method for the front page: every method of a group faces the same situation.

python gallery/run.py            everything (about 1 minute)
python gallery/run.py tracking   one group: space, road, tracking or localisation
"""
import json
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from PIL import Image

ROOT = pathlib.Path(__file__).parents[1]
for topic in ("02_control/01_pid", "02_control/02_pure_pursuit", "02_control/03_stanley", "02_control/04_lqr", "02_control/05_mpc",
              "03_planning/01_astar", "03_planning/02_hybrid_astar", "03_planning/03_rrt_star", "03_planning/04_frenet_lattice",
              "03_planning/05_path_optimization", "04_estimation/01_kalman_filter", "04_estimation/02_ekf_ukf",
              "04_estimation/03_particle_filter", "04_estimation/04_eskf"):
    sys.path.insert(0, str(ROOT / topic))

from adlab.animation import BLUE, GRAY, INK, ORANGE, Car
from adlab.path import Path, s_curve
from adlab.road import draw_road, obstacle_road
from adlab.simulation import CONTROL_DT, metrics, simulate
from adlab.tracking_env import OBS_SCALE
from adlab.vehicle import State, VehicleParams, wrap_angle
from adlab.world import TWO_WALLS_GOAL, TWO_WALLS_START, draw_world, two_walls

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS, SKY, RED, GREEN = VehicleParams(), "#93C5FD", "#DC2626", "#059669"


def palette():
    """The colours of the figures, each mixed with white in four steps: one small table for all frames."""
    table = [round(255 * level) for level in np.linspace(0.0, 1.0, 9) for _ in range(3)]
    for name in (BLUE, ORANGE, GRAY, INK, SKY, RED, GREEN):
        color = np.array(matplotlib.colors.to_rgb(name))
        table += [round(255 * v) for share in (1.0, 0.75, 0.45, 0.2) for v in 1.0 - share * (1.0 - color)]
    picture = Image.new("P", (1, 1))
    picture.putpalette(table)
    return picture


def save(fig, draw, frames, name, milliseconds=100):
    """Draw every frame with few colours, so that the front page stays light."""
    table = palette()
    pictures = []
    for k in frames:
        draw(k)
        fig.canvas.draw()
        pictures.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[:, :, :3]).quantize(palette=table, dither=Image.Dither.NONE))
    plt.close(fig)
    pictures[0].save(RESULTS / f"{name}.gif", save_all=True, append_images=pictures[1:], loop=0,
                     duration=[milliseconds] * (len(pictures) - 1) + [1500])


def canvas(height, rows=1, **options):
    fig, axes = plt.subplots(rows, 1, figsize=(4.2, height), dpi=100, **options)
    for ax in np.atleast_1d(axes):
        ax.tick_params(labelsize=7)
    return fig, axes


# Planning in open space: two walls, the same start and goal, and the same car behind Pure Pursuit at 3 m/s.

def space():
    from astar import astar
    from hybrid_astar import hybrid_astar
    from pure_pursuit import PurePursuit
    from rrt_star import rrt

    world, start, goal = two_walls(), TWO_WALLS_START, TWO_WALLS_GOAL
    wide, numbers = world.inflated(2.0), {}
    grid, hybrid = astar(wide, start, goal, 0.5), hybrid_astar(world, start, goal, allow_reverse=False)
    trees = {"rrt": rrt(wide, start, goal, 3000, star=False), "rrt_star": rrt(wide, start, goal, 3000)}
    cases = {"astar": (grid.path, grid.expanded, None), "hybrid_astar": (hybrid.poses[:, :2], hybrid.expanded[:, :2], None)}
    cases |= {name: (tree.path, tree.nodes, tree.parents) for name, tree in trees.items()}
    for name, (points, seen, parents) in cases.items():
        path = Path.from_xy(*points.T)
        log = simulate(PurePursuit(PARAMS.wheelbase, 3.0), path, State(path.x[0], path.y[0], path.yaw[0], 3.0), PARAMS, end_margin=3.0)
        gap = world.car_clearance(log.x, log.y, log.yaw)
        numbers[name] = {"length": path.s[-1], "max_error": metrics(log)["lateral_max_m"], "clearance": gap.min(), "seen": len(seen)}
        fig, ax = canvas(3.0)
        draw_world(ax, world)
        ax.set(xlabel="", ylabel="")
        for place, color in ((start, GREEN), (goal, RED)):
            ax.plot(*place[:2], "o", color=color, markersize=6, zorder=7)
        dots = ax.plot([], [], ".", color=SKY, markersize=2.5)[0]
        twigs = ax.add_collection(LineCollection([], colors=SKY, linewidths=0.7))
        plan, trail = (ax.plot([], [], style, color=color, linewidth=width)[0] for style, color, width in (("--", GRAY, 1.2), ("-", BLUE, 2)))
        car = Car(ax, BLUE)
        fig.tight_layout(pad=0.4)

        def draw(k):
            n = max(2, round(len(seen) * min(1.0, (k + 1) / 25)))
            if parents is None:
                dots.set_data(*seen[:n].T)
            else:
                child = np.arange(1, n)[parents[1:n] < n]
                twigs.set_segments(np.stack([seen[child], seen[parents[child]]], axis=1))
            if k >= 25:
                plan.set_data(*points.T)
            i = int(np.clip((k - 28) / 36, 0.0, 1.0) * (len(log.t) - 1))
            hit = np.nonzero(gap[:i + 1] < 0.0)[0]
            trail.set_data(log.x[:i + 1], log.y[:i + 1])
            car.set(log.x[i], log.y[i], log.yaw[i], log.steer[i])
            car.body.set_color(RED if len(hit) else BLUE)

        save(fig, draw, range(65), name)
    return numbers


# Planning on a road: three obstacles at 10 m/s.

def road():
    from lattice import LatticePlanner, drive, evaluate
    from path_qp import solve_all_sides
    from pure_pursuit import PurePursuit

    lane, numbers, s = obstacle_road(), {}, np.arange(0.0, 180.0, 0.5)
    planner = LatticePlanner(lane, np.linspace(-lane.half_width, lane.half_width, 33))
    rows = drive(planner, 180.0)
    sides = [found for found in solve_all_sides(lane, s, 0.5).values() if found is not None]
    best = min(sides, key=lambda found: found[1])[0]
    plans = {"lattice": lane.to_xy(rows[:, 1], rows[:, 2]), "path_qp": lane.to_xy(s, best)}
    for name, points in plans.items():
        path = Path.from_xy(*points)
        log = simulate(PurePursuit(PARAMS.wheelbase, 6.0), path, State(path.x[0], path.y[0], path.yaw[0], 10.0), PARAMS, end_margin=10.0)
        smooth = np.convolve(path.curvature, np.ones(5) / 5.0, mode="valid")
        numbers[name] = {"length": path.s[-1], "max_error": metrics(log)["lateral_max_m"], "max_curvature": np.abs(smooth).max(),
                         "clearance": lane.car_clearance(log.x, log.y, log.yaw).min()}
        fig, ax = canvas(1.9)
        draw_road(ax, lane, 190.0)
        ax.set(xlabel="", ylabel="")
        fan = ax.add_collection(LineCollection([], colors=SKY, linewidths=0.6))
        trail, car = ax.plot([], [], color=BLUE, linewidth=2)[0], Car(ax, BLUE)
        if name == "path_qp":
            fan.set_segments([np.column_stack(lane.to_xy(s, d)) for d, _ in sides])
            ax.plot(*points, "--", color=ORANGE, linewidth=1.3)
        fig.subplots_adjust(left=0.1, right=0.98, bottom=0.14, top=0.97)  # fixed: the view moves with the car

        def draw(k):
            i = min(4 * k, len(log.t) - 1)
            trail.set_data(log.x[:i + 1], log.y[:i + 1])
            car.set(log.x[i], log.y[i], log.yaw[i], log.steer[i])
            if name == "lattice":
                now = rows[np.argmin(np.hypot(points[0] - log.x[i], points[1] - log.y[i]))]
                d_speed = np.gradient(rows[:, 2], rows[:, 0])[np.argmin(np.abs(rows[:, 0] - now[0]))]
                _, _, x, y, feasible, _ = planner.candidates((now[1], 10.0, 0.0), (now[2], d_speed, 0.0))
                fan.set_segments(list(np.stack([x, y], axis=2)[feasible][::3]))
            ax.set(xlim=(log.x[i] - 12.0, log.x[i] + 42.0), ylim=(log.y[i] - 11.0, log.y[i] + 11.0))

        save(fig, draw, range(0, 78), name)
    return numbers


# Path tracking: the same S-shaped road at 10 m/s, starting 1 m to the left. Learnt policies and controllers side by side.

class Learnt:
    """A policy that learnt on a straight road. The bend's own steering angle is added from outside."""

    def __init__(self, act):
        self.act = act

    def __call__(self, state, path):
        lateral, heading = path.errors(state)
        needed = np.arctan(PARAMS.wheelbase * path.curvature[path.nearest_index(state)])
        x = np.array([lateral, heading, state.steer - needed]) / OBS_SCALE
        return 0.0, needed + float(np.clip(self.act(x), -1.0, 1.0)) * PARAMS.max_steer


def network(topic, name, activation):
    """Weights that topic 08-05 saved for the car of chapter 05, seed 0."""
    with np.load(ROOT / "08_carla" / "05_learning" / topic / "results" / "policies.npz") as data:
        weights = [data[f"{name}/{i}"] for i in range(6)]

    def forward(x):
        for i in range(0, 6, 2):
            x = weights[i] @ x + weights[i + 1]
            x = activation(x) if i < 4 else x
        return x

    return forward


def tracking():
    from lqr import LQR
    from mpc import MPC
    from pid import LateralPID
    from pure_pursuit import PurePursuit
    from stanley import Stanley

    relu = lambda x: np.maximum(x, 0.0)
    values, ppo, sac = network("01_dqn", "old_9_0", relu), network("02_ppo", "old_limited_0", np.tanh), network("03_sac", "old_1_0", relu)
    drivers = {  # The gains are the "robust" ones of topic 02-06.
        "pid": lambda: LateralPID(0.4, 0.0, 0.24), "pure_pursuit": lambda: PurePursuit(PARAMS.wheelbase, 6.0),
        "stanley": lambda: Stanley(PARAMS.wheelbase, 2.0), "lqr": lambda: LQR(PARAMS, 10.0, q_lateral=100.0, r=1000.0),
        "mpc": lambda: MPC(PARAMS, 10.0, q_lateral=1.0, r=10.0),
        "dqn": lambda: Learnt(lambda x: np.linspace(-1.0, 1.0, 9)[values(x).argmax()]),
        "ppo": lambda: Learnt(lambda x: ppo(x)[0]), "sac": lambda: Learnt(lambda x: np.tanh(sac(x)[0]))}
    lane, numbers = s_curve(), {}
    for name, make in drivers.items():
        log = simulate(make(), lane, State(y=1.0, v=10.0), PARAMS)
        far = metrics(simulate(make(), lane, State(y=3.0, v=10.0), PARAMS))["lateral_rms_m"]
        numbers[name] = {"rms": metrics(log)["lateral_rms_m"], "late_rms": float(np.sqrt(np.mean(log.lateral_error[60:] ** 2))),
                         "steer_rate": metrics(log)["steer_rate_rms_deg_s"], "rms_from_3m": far}
        fig, (ax, low) = canvas(2.4, 2, height_ratios=(1.25, 1.0))
        ax.plot(lane.x, lane.y, "--", color=GRAY, linewidth=1.2)
        ax.set(aspect="equal")
        low.axhline(0.0, color=GRAY, linestyle="--", linewidth=1)
        low.set(xlim=(0, 12), ylim=(-0.5, 1.1))
        low.set_title("lateral error [m] over time [s]", fontsize=7, loc="left", color=INK, pad=3)
        low.grid(alpha=0.3)
        trail, error, car = ax.plot([], [], color=BLUE, linewidth=2)[0], low.plot([], [], color=BLUE, linewidth=1.8)[0], Car(ax, BLUE)
        ax.set(xlim=(-10, 32), ylim=(-5, 5))
        fig.tight_layout(pad=0.4)

        def draw(k):
            i = min(3 * k, len(log.t) - 1)
            trail.set_data(log.x[:i + 1], log.y[:i + 1])
            error.set_data(log.t[:i + 1], log.lateral_error[:i + 1])
            car.set(log.x[i], log.y[i], log.yaw[i], log.steer[i])
            ax.set(xlim=(log.x[i] - 10.0, log.x[i] + 32.0), ylim=(log.y[i] - 5.0, log.y[i] + 5.0))

        save(fig, draw, range(0, round(12.0 / CONTROL_DT / 3)), name)
    return numbers


# Localisation: the same 30 s drive for every filter, 20 draws of the noise.

SPEED, DT, FINE, STEPS, SEEDS = 3.0, 0.1, 0.01, 300, 20
LANDMARKS = np.array([[20.0, 15.0], [45.0, -10.0], [60.0, 30.0]])
GNSS_STD = 1.0


def localisation():
    from eskf import GRAVITY, TH, ESKF, ImuNoise, exp_so3
    from filters import EKF, UKF, measure, motion
    from kalman import constant_velocity, predict, update
    from particle_filter import ParticleFilter

    t = FINE * np.arange(STEPS * 10)
    steer, pose = np.deg2rad(8.0) * np.sin(0.3 * t), [np.zeros(3)]
    for angle in steer:
        pose.append(motion(pose[-1], (SPEED, angle), PARAMS.wheelbase, FINE))
    fine = np.array(pose)
    truth = fine[10::10]
    v = SPEED * np.column_stack([np.cos(fine[:, 2]), np.sin(fine[:, 2]), np.zeros(len(fine))])
    turns = np.array([exp_so3(np.array([0.0, 0.0, yaw])) for yaw in fine[:, 2]])
    accel = np.einsum("kji,kj->ki", turns[:-1], np.diff(v, axis=0) / FINE - GRAVITY)
    gyro = np.column_stack([np.zeros((len(steer), 2)), np.diff(fine[:, 2]) / FINE])
    input_std, reading_std = np.array([0.3, np.deg2rad(1.0)]), np.array([0.3, np.deg2rad(2.0)])

    def fixes(rng):
        """GNSS position once per second, shared by KF and ESKF."""
        return truth[9::10, :2] + rng.normal(0.0, GNSS_STD, (STEPS // 10, 2))

    def kf(seed):
        rng = np.random.default_rng(seed)
        gnss, F1, H1 = fixes(rng), *constant_velocity(DT, 3.0)
        F, Q = np.kron(F1, np.eye(2)), np.kron(H1, np.eye(2))
        H, x, P = np.eye(2, 4), np.zeros(4), np.diag([5.0, 5.0, 3.0, 3.0]) ** 2
        for k in range(STEPS):
            x, P = predict(x, P, F, Q)
            if k % 10 == 9:
                x, P = update(x, P, gnss[k // 10], H, GNSS_STD**2 * np.eye(2))
            yield x[:2], P[:2, :2], None

    def eskf(seed):
        rng = np.random.default_rng(seed)
        gnss, noise = fixes(rng), ImuNoise()
        std = np.repeat([1.0, 0.5, np.deg2rad(3.0), 0.05, np.deg2rad(0.1)], 3)
        off = std * rng.normal(size=15)
        one = ESKF(np.array([*fine[0, :2], 0.0]) - off[:3], v[0] - off[3:6], turns[0] @ exp_so3(-off[TH]), np.diag(std**2), noise)
        for k in range(STEPS):
            for j in range(10 * k, 10 * k + 10):
                one.predict(accel[j] + off[9:12] + rng.normal(0.0, noise.accel, 3), gyro[j] + off[12:] + rng.normal(0.0, noise.gyro, 3), FINE)
            if k % 10 == 9:
                one.update_position(np.array([*gnss[k // 10], rng.normal(0.0, GNSS_STD)]), GNSS_STD)
            yield one.p[:2].copy(), one.cov[:2, :2].copy(), None

    def landmarks(estimator, seed):
        """Start about 5 m off, then one range and bearing per step."""
        rng = np.random.default_rng(seed)
        P = np.diag([5.0, 5.0, np.deg2rad(30.0)]) ** 2
        x = np.sqrt(np.diag(P)) * rng.normal(size=3)
        for k in range(STEPS):
            u = np.array([SPEED, steer[10 * k + 5]]) + input_std * rng.normal(size=2)
            z = measure(truth[k], LANDMARKS[k % 3]) + reading_std * rng.normal(size=2)
            x, P = estimator.predict(x, P, u, PARAMS.wheelbase, DT, np.diag(input_std**2))
            x, P = estimator.update(x, P, z, LANDMARKS[k % 3], np.diag(reading_std**2))
            yield x[:2], P[:2, :2], None

    def particles(seed):
        """The start is not known at all; ranges only, twice per second."""
        rng = np.random.default_rng(seed)
        one = ParticleFilter(3000, [-20.0, -30.0, -np.pi], [85.0, 50.0, np.pi], rng)
        for k in range(STEPS):
            u = np.array([SPEED, steer[10 * k + 5]]) + input_std * rng.normal(size=2)
            one.predict(u[0] * DT, u[0] / PARAMS.wheelbase * np.tan(u[1]) * DT, 0.03, np.deg2rad(0.5))
            if k % 5 == 4:
                one.update(np.hypot(*(LANDMARKS - truth[k, :2]).T) + rng.normal(0.0, 0.3, 3), LANDMARKS, 0.5)
            yield one.estimate()[:2], np.cov(one.particles[:, :2].T, aweights=one.weights), one.particles[::6, :2].copy()

    filters = {"kalman": kf, "ekf": lambda seed: landmarks(EKF(), seed), "ukf": lambda seed: landmarks(UKF(), seed),
               "particle": particles, "eskf": eskf}
    numbers, circle = {}, np.stack([f(np.linspace(0.0, 2.0 * np.pi, 50)) for f in (np.cos, np.sin)])
    for name, run in filters.items():
        runs = [list(run(seed)) for seed in range(SEEDS)]
        errors = np.array([[np.hypot(*(x - real[:2])) for (x, _, _), real in zip(one, truth)] for one in runs])
        end = np.sqrt(np.mean(errors[:, -100:] ** 2, axis=1))  # RMS over the last 10 s, one value per draw.
        numbers[name] = {"start": np.median(errors[:, 0]), "last_10s": np.median(end), "found": np.mean(end < 3.0)}
        track, guess = runs[0], np.array([x for x, _, _ in runs[0]])
        fig, ax = canvas(3.0)
        ax.plot(*truth[:, :2].T, "--", color=GRAY, linewidth=1.2)
        if name in ("ekf", "ukf", "particle"):
            ax.plot(*LANDMARKS.T, "^", color=INK, markersize=6)
        cloud = ax.plot([], [], ".", color=SKY, markersize=2)[0]
        trail, belief = ax.plot([], [], color=BLUE, linewidth=1.6)[0], ax.plot([], [], color=ORANGE, linewidth=1.3)[0]
        dots = ax.plot([], [], "x", color=GRAY, markersize=4)[0]
        car, gnss = Car(ax, GREEN), fixes(np.random.default_rng(0))
        ax.set(aspect="equal", xlim=(-15, 80), ylim=(-18, 46))
        fig.tight_layout(pad=0.4)

        def draw(k):
            x, P, swarm = track[k]
            trail.set_data(*guess[:k + 1].T)
            belief.set_data(*(x[:, None] + 2.0 * np.linalg.cholesky(P + 1e-9 * np.eye(2)) @ circle))
            car.set(*truth[k], steer[10 * k])
            if swarm is not None:
                cloud.set_data(*swarm.T)
            if name in ("kalman", "eskf"):
                dots.set_data(*gnss[:(k + 1) // 10].T)

        save(fig, draw, [*range(0, 30, 2), *range(30, STEPS, 5)], name)
    return numbers


def one_group(name):
    return globals()[name]()


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    file = RESULTS / "numbers.json"
    numbers = json.loads(file.read_text("utf-8")) if file.exists() else {}
    groups = sys.argv[1:] or ("space", "road", "tracking", "localisation")
    with ProcessPoolExecutor(4) as pool:
        for group, found in zip(groups, pool.map(one_group, groups)):
            numbers[group] = {name: {k: round(float(v), 4) for k, v in row.items()} for name, row in found.items()}
            print(group, json.dumps(numbers[group], indent=1))
    file.write_text(json.dumps(numbers, indent=1) + "\n", encoding="utf-8")
