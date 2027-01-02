"""Topic 04-03 in CARLA's Town01: where are we, when all we see are poles without names? `--replot` needs no server."""
import argparse
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import distance_transform_edt

HERE = pathlib.Path(__file__).parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(ROOT / "04_estimation" / "03_particle_filter"), str(HERE.parent / "02_ekf_ukf")]

from adlab.vehicle import wrap_angle
from particle_filter import ParticleFilter, effective_count, systematic_resample

RESULTS = HERE / "results"
TOWN, STRIDE = "Town01_Opt", 5  # We use every fifth scan, one in 0.5 s, as the original does.
RANGE_STD, DISTANCE_STD, TURN_STD = 0.5, 0.1, np.deg2rad(1.0)  # As in the original topic.
REACH, CELL, MARGIN = 40.0, 0.25, 60.0
STREETS = {  # Lanes of the three parallel streets in CARLA's coordinates: start, length, and the turn at the end.
    "north_east": (200.0, 59.5, 190.0, -90.0), "middle_east": (200.0, 133.3, 190.0, 90.0), "south_east": (200.0, 199.3, 190.0, 90.0),
    "north_west": (225.0, 55.5, 190.0, 90.0), "middle_west": (225.0, 129.5, 190.0, -90.0), "south_west": (225.0, 195.3, 190.0, 90.0),
}
COUNTS, RUNS = (100, 200, 400, 800, 1600, 3200, 6400, 12800), 240
MIRROR_COUNT, MIRROR_RUNS = 100_000, 20
REPAIRS, REPAIR_COUNTS = ((0.5, 1.0), (1.0, 1.0), (2.0, 1.0), (0.5, 0.3), (0.5, 0.1)), (1600, 6400)  # Assumed noise [m] and power of the likelihood.
POWER = 0.1  # Equation (2): the one we keep. Chosen on the starts of the first table, then tried on new ones.
PAIR_STREET, PAIR = "north_east", ((295.9, -53.3), (330.0, -51.0))  # Two lamps beside the lane, both in sight before and during the turn.
NEAR = np.array([1.5, np.deg2rad(5.0)])  # A particle this close to the truth counts as a hit.
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"


class Field:
    """Distance to the nearest pole of the map, looked up on a grid."""

    def __init__(self, poles):
        self.low = poles.min(axis=0) - MARGIN
        shape = np.ceil((poles.max(axis=0) + MARGIN - self.low) / CELL).astype(int)
        free = np.ones(shape, bool)
        free[tuple(((poles - self.low) / CELL).astype(int).T)] = False
        self.distance = (distance_transform_edt(free) * CELL).astype(np.float32)

    def __call__(self, points):
        cell = ((points - self.low) / CELL).astype(int)
        inside = np.all((cell >= 0) & (cell < self.distance.shape), axis=-1)
        cell = np.where(inside[..., None], cell, 0)
        return np.where(inside, self.distance[cell[..., 0], cell[..., 1]], MARGIN)


@lru_cache
def field_of(poles):
    """The grid takes longer to make than a short drive; `poles` are the bytes of the map."""
    return Field(np.frombuffer(poles).reshape(-1, 2))


class PoleFilter(ParticleFilter):
    """The original filter, except that a detection does not say which pole it is: the nearest pole of the map has to explain it."""

    def __init__(self, particles, rng, std=RANGE_STD, power=1.0):
        super().__init__(len(particles), -1.0, 1.0, rng)
        self.std, self.power = std, power
        self.particles = particles.copy()

    def update_scan(self, seen, field, outlier_rate):
        """Equation (1): a detection belongs to the nearest pole, or to nothing on the map with probability `outlier_rate`."""
        log_hit = np.zeros(len(self.particles))
        c, s = np.cos(self.particles[:, 2]), np.sin(self.particles[:, 2])
        for x, y in seen:
            d = field(self.particles[:, :2] + np.column_stack([c * x - s * y, s * x + c * y]))
            hit = -0.5 * (d / self.std) ** 2 - np.log(2.0 * np.pi * self.std**2)
            if outlier_rate > 0.0:
                hit = np.logaddexp(np.log(1.0 - outlier_rate) + hit, np.log(outlier_rate / (np.pi * REACH**2)))
            log_hit += hit
        log_weights = np.log(self.weights + 1e-300) + self.power * log_hit  # Equation (2).
        weights = np.exp(log_weights - log_weights.max())
        self.weights = weights / weights.sum()
        if effective_count(self.weights) < self.resample_ratio * len(self.weights):
            self.particles = self.particles[systematic_resample(self.weights, self.rng)]
            self.weights = np.full(len(self.weights), 1.0 / len(self.weights))


def motion(rows):
    """Distance and turn between two scans."""
    return np.hypot(*np.diff(rows[:, :2], axis=0).T), wrap_angle(np.diff(rows[:, 2]))


def on_map(poses, seen):
    c, s = np.cos(poses[..., 2]), np.sin(poses[..., 2])
    return np.stack([poses[..., 0] + c * seen[..., 0] - s * seen[..., 1], poses[..., 1] + s * seen[..., 0] + c * seen[..., 1]], axis=-1)


def on_lanes(lanes, count, rng):
    """Particles anywhere on the lanes of the town, heading roughly along them."""
    some = lanes[rng.integers(len(lanes), size=count)]
    along, across = rng.uniform(-1.5, 1.5, count), rng.normal(0.0, 0.3, count)
    c, s = np.cos(some[:, 2]), np.sin(some[:, 2])
    return np.column_stack([some[:, 0] + c * along - s * across, some[:, 1] + s * along + c * across, some[:, 2] + rng.normal(0.0, np.deg2rad(3.0), count)])


def run_scans(rows, seen, particles, field, rate, rng, snapshots=None, std=RANGE_STD, power=1.0):
    """Follow a drive. Returns error, spread of the cloud and NEES after every scan, and whether a particle stayed near the truth."""
    one, out = PoleFilter(particles, rng, std, power), []
    distances, turns = motion(rows)
    for k, (d, t) in enumerate(zip(distances, turns), 1):
        one.predict(d, t, DISTANCE_STD, TURN_STD)
        one.update_scan(seen[k][np.isfinite(seen[k][:, 0])], field, rate)
        error = one.estimate()[:2] - rows[k, :2]
        cov = np.cov(one.particles[:, :2].T, aweights=one.weights, ddof=0) + 1e-9 * np.eye(2)
        gap = one.particles - rows[k, :3]
        alive = ((np.hypot(gap[:, 0], gap[:, 1]) < NEAR[0]) & (np.abs(wrap_angle(gap[:, 2])) < NEAR[1])).any()
        out.append((np.hypot(*error), np.sqrt(np.trace(cov)), error @ np.linalg.solve(cov, error), alive))
        if snapshots is not None:
            snapshots.append((one.particles.copy(), one.weights.copy()))
    return np.array(out)


def search(job):
    """Find the car from nothing. One line: success, a particle near the truth at the start, one still there at the end, final spread and error."""
    data, name, begin, count, seed, std, power = job
    rng = np.random.default_rng(seed)
    rows, seen = (data[f"{kind}_{name}"][begin:begin + 20 * STRIDE + 1:STRIDE] for kind in ("rows", "seen"))
    cloud = on_lanes(data["lanes"], count, rng)
    gap = cloud - rows[0, :3]
    hit = ((np.hypot(gap[:, 0], gap[:, 1]) < NEAR[0]) & (np.abs(wrap_angle(gap[:, 2])) < NEAR[1])).any()
    out = run_scans(rows, seen, cloud, field_of(data["map"].tobytes()), float(data["rate"]), rng, std=std, power=power)
    return out[-4:, 0].mean() < 1.5, hit, out[-1, 3], out[-1, 1], out[-1, 0]


def track(job):
    """Known start, more or fewer things that are not on the map."""
    data, name, begin, share, rate, seed = job
    rng = np.random.default_rng(seed)
    rows, seen = (data[f"{kind}_{name}"][begin:begin + 40 * STRIDE + 1:STRIDE].copy() for kind in ("rows", "seen"))
    strange = ~data[f"good_{name}"][begin:begin + 40 * STRIDE + 1:STRIDE]
    seen[strange & (rng.random(strange.shape) > share)] = np.nan
    used = np.isfinite(seen[..., 0])
    cloud = rows[0, :3] + rng.uniform(-1.0, 1.0, (1000, 3)) * [2.0, 2.0, 0.2]
    return run_scans(rows, seen, cloud, field_of(data["map"].tobytes()), rate, rng), (used & strange).sum() / used.sum()


def lamps(poles):
    """Which poles of the map are the two lamps."""
    return np.any([np.hypot(*(poles - one).T) < 0.3 for one in PAIR], axis=0)


def beside(points):
    """Signed distance to the line through the two lamps."""
    (x, y), (x2, y2) = PAIR
    return ((x2 - x) * (points[..., 1] - y) - (y2 - y) * (points[..., 0] - x)) / np.hypot(x2 - x, y2 - y)


def mirror(job):
    """Original filter with distances to two named lamps, which leave a mirror image; `extra` adds all other poles."""
    data, name, begin, extra, seed, keep = job
    rng = np.random.default_rng(seed)
    part = slice(begin, begin + 16 * STRIDE + 1, STRIDE)
    rows, seen, who = data[f"rows_{name}"][part], data[f"seen_{name}"][part], data[f"who_{name}"][part]
    allowed = lamps(data["map"]) | extra
    line = np.mean(PAIR, axis=0)[1]
    low, high = np.array([rows[0, 0] - 30.0, line - 20.0, -np.pi]), np.array([rows[0, 0] + 30.0, line + 20.0, np.pi])
    one, share, clouds = ParticleFilter(MIRROR_COUNT, low, high, rng), [], []
    for k, (d, t) in enumerate(zip(*motion(rows)), 1):
        one.predict(d, t, DISTANCE_STD, TURN_STD)
        use = (who[k] >= 0) & allowed[who[k]]
        if use.any():
            one.update(np.hypot(*seen[k][use].T), data["map"][who[k][use]], RANGE_STD)
        other = beside(one.particles) * beside(rows[k]) < 0.0
        share.append(one.weights[other].sum())
        if keep:
            clouds.append((one.particles.copy(), one.weights.copy()))
    return (share, clouds) if keep else share


def prepare(raw):
    """Name every detection by the pole of the map next to it, with the true pose: -1 where there is none."""
    data = {k: v.astype(float) for k, v in raw.items()}
    strange = total = 0
    for name in STREETS:
        rows, seen = data[f"rows_{name}"], data[f"seen_{name}"]
        points = on_map(rows[:, None, :3], seen)
        gaps = np.linalg.norm(points[:, :, None] - data["map"], axis=3)
        gaps[~np.isfinite(gaps)] = np.inf
        who = np.where(gaps.min(axis=2) < 0.5, gaps.argmin(axis=2), -1)
        data[f"who_{name}"], data[f"good_{name}"] = who, who >= 0
        total, strange = total + np.isfinite(seen[..., 0]).sum(), strange + (np.isfinite(seen[..., 0]) & (who < 0)).sum()
    data["rate"] = strange / total
    return data, total


def turn_step(rows):
    """First scan of the turn at the end of the street."""
    return int(np.argmax(np.abs(wrap_angle(rows[:, 2] - rows[0, 2])) > np.deg2rad(3.0)))


def share(name, data):
    return {k: v for k, v in data.items() if k in ("map", "lanes", "rate") or k.endswith(name)}


def report(raw, pool):
    data, total = prepare(raw)
    lines = ["# 라이다가 찾은 물체", "", f"여섯 번의 주행에서 기둥처럼 보이는 물체를 {total}번 찾았다. 그중 {data['rate']:.0%}는 지도에 없는 것이다. 지도의 기둥은 {len(data['map'])}개다.", ""]

    name = PAIR_STREET
    rows = data[f"rows_{name}"]
    bend = turn_step(rows)
    lines += [f"# 거울상 (가로등 두 개까지의 거리만 사용, 입자 {MIRROR_COUNT}개, {MIRROR_RUNS}회)", "", f"직진하는 차는 두 가로등을 잇는 선에서 {abs(beside(rows[bend - 8 * STRIDE])):.1f} m 떨어져 있다.", "",
              "| 주행 | 사용한 것 | 거울상 쪽 가중치: 2초 | 4초 | 6초 | 8초 |", "| --- | --- " + "| ---: " * 4 + "|"]
    shares = {}
    for label, begin, extra in (("직진", bend - 20 * STRIDE, False), ("4초 후 우회전", bend - 8 * STRIDE, False), ("직진", bend - 20 * STRIDE, True)):
        runs = np.array(list(pool.map(mirror, [(share(name, data), name, begin, extra, seed, False) for seed in range(MIRROR_RUNS)])))
        shares[label, extra] = runs
        lines.append(f"| {label} | {'보이는 기둥 전부' if extra else '가로등 2개'} | " + " | ".join(f"{runs[:, k].mean():.2f}" for k in (3, 7, 11, 15)) + " |")
    _, clouds = mirror((share(name, data), name, bend - 8 * STRIDE, False, 0, True))
    mirror_figure(data, rows[bend - 8 * STRIDE:][::STRIDE], clouds)

    jobs = {count: [] for count in COUNTS}
    for count in COUNTS:
        for seed in range(RUNS):
            street = list(STREETS)[seed % len(STREETS)]
            last = len(data[f"rows_{street}"]) - 20 * STRIDE - 1
            jobs[count].append((share(street, data), street, int(np.random.default_rng(1000 + seed).integers(0, last)), count, seed))
    found = {count: np.array(list(pool.map(search, [(*job, RANGE_STD, 1.0) for job in jobs[count]], chunksize=10)), dtype=float) for count in COUNTS}
    base = found[COUNTS[2]][:, 0].mean()
    p = 1.0 - (1.0 - base) ** (1.0 / COUNTS[2])
    start = np.mean([1.0 - (1.0 - f[:, 1].mean()) ** (1.0 / n) for n, f in found.items() if 0.02 < f[:, 1].mean() < 0.98])
    lines += ["", f"# 입자 수와 성공률 (도시 전체의 차로에서 찾기, {RUNS}회씩)", "", f"성공률로 맞춘 p = {p:.6f} (N = {COUNTS[2]}), 처음에 정답 근처에 놓이는 비율로 맞춘 p = {start:.6f}", "",
              "| 입자 수 | 식 (5)의 예측 | 성공률 | 처음에 정답 근처에 입자가 있던 비율 | 그중 끝까지 살아남은 비율 | 틀린 답을 확신한 비율 |", "| ---: " * 6 + "|"]
    for count, f in found.items():
        ok, hit, alive, spread, error = f.T
        lines.append(f"| {count} | {1.0 - (1.0 - p) ** count:.2f} | {ok.mean():.2f} | {hit.mean():.2f} | {alive[hit > 0].mean() if hit.any() else np.nan:.2f} | {np.mean((error > 10.0) & (spread < 5.0)):.2f} |")
    lines += ["", f"# 고치기: 잡음을 크게 알려 주거나 가능도를 거듭제곱하기 (위와 같은 출발점, {RUNS}회씩)", "", "| 입자 수 | 알려 준 잡음 [m] | 거듭제곱 | 성공률 | 정답 근처의 입자가 끝까지 살아남은 비율 | 틀린 답을 확신한 비율 | 성공했을 때의 오차 중앙값 [m] |", "| ---: " * 7 + "|"]
    for count in REPAIR_COUNTS:
        for std, power in REPAIRS:
            f = np.array(list(pool.map(search, [(*job, std, power) for job in jobs[count]], chunksize=10)), dtype=float)
            lines.append(f"| {count} | {std:g} | {power:g} | " + " | ".join(outcome(f)) + " |")
    lines += ["", f"# 거듭제곱 {POWER:g}, 새 출발점과 새 시드 ({RUNS}회씩)", "", "| 입자 수 | 처음에 정답 근처에 입자가 있던 비율 | 성공률 | 그중 끝까지 살아남은 비율 | 틀린 답을 확신한 비율 | 성공했을 때의 오차 중앙값 [m] |", "| ---: " * 6 + "|"]
    repaired = {}
    for count in COUNTS:
        fresh = [(*job[:2], int(np.random.default_rng(5000 + k).integers(0, len(job[0][f"rows_{job[1]}"]) - 20 * STRIDE - 1)), count, 5000 + k, RANGE_STD, POWER) for k, job in enumerate(jobs[count])]
        f = repaired[count] = np.array(list(pool.map(search, fresh, chunksize=10)), dtype=float)
        lines.append(f"| {count} | {f[:, 1].mean():.2f} | " + " | ".join(outcome(f)) + " |")
    count_figure(found, repaired, p, start)

    lines += ["", "# 지도에 없는 물체 (대략의 위치를 알고 출발, 입자 1000개, 60회)", "", "| 지도에 없는 것의 비율 | 가능도 | 위치 오차 중앙값 [m] | NEES 중앙값 (일관되면 1.39) | 실패율 |", "| ---: | --- | ---: | ---: | ---: |"]
    for keep in (0.0, 0.1, 0.4, 1.0):
        for label, rate in (("정규분포", 0.0), ("혼합, 0.1", 0.1), (f"혼합, 잰 비율 {data['rate']:.2f}", float(data["rate"]))):
            runs, rates = zip(*pool.map(track, [(share(s, data), s, 20 + 5 * (seed % 10), keep, rate, seed) for seed in range(60) for s in [list(STREETS)[seed % len(STREETS)]]], chunksize=5))
            runs = np.array(runs)
            lines.append(f"| {np.mean(rates):.0%} | {label} | {np.median(runs[:, 10:, 0]):.2f} | {np.median(runs[:, 10:, 2]):.2f} | {np.mean(runs[:, -5:, 0].mean(axis=1) > 3.0):.0%} |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    search_figure(data)


def mirror_figure(data, truth, clouds):
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.2), sharey=True)
    row, middle = lamps(data["map"]), np.mean(PAIR, axis=0)[1]
    for ax, k in zip(axes, (0, 7, 15)):
        cloud, weights = clouds[k]
        shown = np.random.default_rng(0).choice(len(cloud), 1500, p=weights)
        ax.plot(*data["lanes"][:, :2].T, ".", color="#D1D5DB", markersize=2, label="lanes")
        ax.plot(*cloud[shown, :2].T, ".", color=BLUE, markersize=3, alpha=0.3, label="particles")
        ax.plot(*truth[:k + 2, :2].T, color=ORANGE, label="true path")
        ax.plot(*truth[k + 1, :2], "o", color=ORANGE)
        ax.plot(*data["map"][row].T, "^", color="#111827", label="the two lamps")
        ax.axline(*PAIR, color=GRAY, linestyle="--", linewidth=1)
        ax.set(xlim=(truth[0, 0] - 30, truth[0, 0] + 40), ylim=(min(middle - 22, truth[:17, 1].min() - 6), middle + 22), aspect="equal", xlabel="x [m]", title=f"t = {(k + 1) * 0.5:g} s")
    axes[0].set_ylabel("y [m]")
    save(fig, "mirror.png", [axes[2]])


def outcome(f):
    """Success, survival of the particles near the truth, sure of a wrong place, and error after a success."""
    ok, hit, alive, spread, error = f.T
    return [f"{x:.2f}" for x in (ok.mean(), alive[hit > 0].mean(), np.mean((error > 10.0) & (spread < 5.0)), np.median(error[ok > 0]))]


def count_figure(found, repaired, p, start):
    counts = np.array(list(found))
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.semilogx(counts, 1.0 - (1.0 - p) ** counts, "--", color=ORANGE, label="topic 04-03, eq. (5), fitted to the success at N = 400")
    ax.semilogx(counts, 1.0 - (1.0 - start) ** counts, "--", color=GRAY, label="the same, fitted to the starts")
    ax.semilogx(counts, [f[:, 1].mean() for f in found.values()], "s", color=GRAY, label="a particle starts near the truth")
    ax.semilogx(counts, [f[:, 0].mean() for f in found.values()], "o", color=BLUE, label="success")
    ax.semilogx(counts, [np.mean((f[:, 4] > 10.0) & (f[:, 3] < 5.0)) for f in found.values()], "x", color=RED, label="sure of a wrong place")
    ax.semilogx(counts, [f[:, 0].mean() for f in repaired.values()], "o", color=GREEN, markerfacecolor="none", label="success, equation (2)")
    ax.semilogx(counts, [np.mean((f[:, 4] > 10.0) & (f[:, 3] < 5.0)) for f in repaired.values()], "x", color=GREEN, label="sure of a wrong place, equation (2)")
    ax.set(xlabel="number of particles N", ylabel="share of runs", ylim=(-0.03, 1.35), title="Finding the car in the whole of Town01")
    save(fig, "count.png")


def search_figure(data):
    """Where the cloud sits after 0.5, 3 and 10 s when we start anywhere in town, with the repaired weights."""
    name, begin = "middle_east", 40
    rows, seen = (data[f"{kind}_{name}"][begin:begin + 20 * STRIDE + 1:STRIDE] for kind in ("rows", "seen"))
    snapshots, rng = [], np.random.default_rng(0)
    run_scans(rows, seen, on_lanes(data["lanes"], 50_000, rng), field_of(data["map"].tobytes()), float(data["rate"]), rng, snapshots, power=POWER)
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.6), sharey=True)
    for ax, k in zip(axes, (0, 5, 19)):
        cloud, weights = snapshots[k]
        shown = rng.choice(len(cloud), 3000, p=weights)
        ax.plot(*data["lanes"][:, :2].T, ".", color="#D1D5DB", markersize=2)
        ax.plot(*data["map"].T, "^", color="#111827", markersize=3, label="poles of the map")
        ax.plot(*cloud[shown, :2].T, ".", color=BLUE, markersize=6, alpha=0.3, label="particles")
        ax.plot(*rows[k + 1, :2], "o", markerfacecolor="none", markeredgecolor=ORANGE, markersize=16, markeredgewidth=2, label="the car")
        ax.set(aspect="equal", xlabel="x [m]", title=f"t = {(k + 1) * 0.5:g} s", xlim=(-20, 420), ylim=(-350, 20))
    save(fig, "search.png", [axes[0]], (0.47, 0.1))


def save(fig, name, legends=None, place="best"):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
    for ax in legends or fig.axes:
        ax.legend(fontsize=7, ncol=2 if len(ax.get_lines()) > 6 else 1, loc=place)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=130)
    plt.close(fig)


def record(port, names):
    """One file per drive, so that they can be made one at a time; the last one joins them."""
    import scans
    import town
    from poles import survey
    scans.load(port, TOWN)
    with town.town_world(port, TOWN) as world:
        if not (RESULTS / "part_map.npz").exists():
            lanes = np.array([(p.transform.location.x, -p.transform.location.y, -np.deg2rad(p.transform.rotation.yaw)) for p in world.get_map().generate_waypoints(3.0)])
            np.savez_compressed(RESULTS / "part_map.npz", map=survey(world, scans.spots(world))[:, :2], lanes=lanes)
        for name in names:
            rows, seen = scans.record(world, town.Road(TOWN, *STREETS[name]), list(STREETS).index(name))
            np.savez_compressed(RESULTS / f"part_{name}.npz", **{f"rows_{name}": rows.astype(np.float32), f"seen_{name}": seen.astype(np.float32)})
    join()


def load(file):
    with np.load(file) as data:
        return dict(data)


def join():
    parts = [RESULTS / f"part_{name}.npz" for name in ("map", *STREETS)]
    if all(p.exists() for p in parts):
        np.savez_compressed(RESULTS / "data.npz", **{k: v for p in parts for k, v in load(p).items()})
        for p in parts:
            p.unlink()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    parser.add_argument("--streets", nargs="*", default=list(STREETS), help="record only these")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        record(args.port, args.streets)
    if args.replot or len(args.streets) == len(STREETS):
        with ProcessPoolExecutor(5) as pool:
            report(load(RESULTS / "data.npz"), pool)
