"""RRT and RRT* of topic 03-03 in the parking lot of 08_carla/03_planning/01_astar. `--replot` needs no server."""
import argparse
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import mannwhitneyu

HERE = pathlib.Path(__file__).parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE.parent / "01_astar"), str(HERE.parent / "02_hybrid_astar"), str(ROOT / "03_planning" / "01_astar"), str(ROOT / "03_planning" / "03_rrt_star")]

import lot
import slow_drive
from adlab.world import World, draw_world
from astar import astar
from rrt_star import rrt, shortest_path

RESULTS = HERE / "results"
GRAY, BLUE, ORANGE, RED, GREEN, SKY = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669", "#93C5FD"
MARGIN, SAMPLES, SEEDS = 2.0, 3000, 15  # As in topic 03-03.
CHECKPOINTS = (500, 1000, 2000, 3000)
FIXED = "RRT*, area fixed"
ORIGINAL = {"RRT": (1.439, 1.439, 1.439, 1.439), "RRT*": (1.108, 1.043, 1.025, 1.019), FIXED: (1.108, 1.043, 1.025, 1.019)}
TITLES = {"RRT": "RRT", "RRT*": "RRT\\*, 코드 그대로", FIXED: "RRT\\*, 넓이를 고침"}
WIDTHS, GAP_SEEDS, LIMIT = (4.0, 2.0, 1.0, 0.5), 40, 20000
ORIGINAL_GAP = {8.0: 49, 4.0: 62, 2.0: 190, 1.0: 758, 0.5: 2286}
GAP_Y = float(np.mean(lot.SLOTS[10:12]) - lot.ORIGIN[1])  # Middle of the two empty slots in rows A and B.
CROP = np.array([0.5, GAP_Y - 20.0, 24.0, GAP_Y + 20.0])  # Both rows fill this part of the lot from side to side, except for the gap.
DRIVEN, SPEED, LOOKAHEAD, FILMED = 5, 3.0, 3.0, 0  # Seeds that are driven, and the one that is filmed.


class Counted:
    """The same obstacles, but `boxes` is one box as large as the ground they cover together.

    rrt() subtracts the areas of all boxes one by one. Grown boxes of cars side by side overlap, so the free area came out negative here.
    """

    def __init__(self, world):
        self.bounds, self.is_free, self.segments_free = world.bounds, world.is_free, world.segments_free
        low, high = world.bounds[:2], world.bounds[2:]
        x, y = np.meshgrid(*(np.arange(a + 0.05, b, 0.1) for a, b in zip(low, high)))
        self.free_area = float(world.is_free(x, y).mean() * np.prod(high - low))
        self.boxes = np.array([[0.0, 0.0, 1.0, np.prod(high - low) - self.free_area]])


def grow(job):
    name, seed = job
    world = lot.load().inflated(MARGIN)
    run = rrt(Counted(world) if name == FIXED else world, lot.START, lot.GOAL, SAMPLES, seed, star=name != "RRT")
    return run.history, run.path, run.nodes, run.parents


def rows_with_gap():
    """Boxes of rows A and B inside the crop: what stands between the west and the middle aisle. Their gap in y, and their reach in x."""
    boxes = lot.load().boxes
    inside = (boxes[:, 0] > 4.0) & (boxes[:, 2] < 20.5) & (boxes[:, 3] > CROP[1]) & (boxes[:, 1] < CROP[3])
    boxes = boxes[inside]
    low, high = boxes[boxes[:, 3] < GAP_Y, 3].max(), boxes[boxes[:, 1] > GAP_Y, 1].min()
    return boxes, low, high


def shrunk(kind, width):
    """The crop with the obstacles grown until `width` metres of the gap are left. `kind` lot: the parked cars; slab: one solid block instead of them.

    The slots that stand empty between the cars are closed in both, so that the gap is the only way through.
    """
    boxes, low, high = rows_with_gap()
    margin = (high - low - width) / 2.0
    left, right = boxes[:, 0].min(), boxes[:, 2].max()
    if kind == "slab":
        boxes = np.array([[left, CROP[1] - 5.0, right, low], [left, high, right, CROP[3] + 5.0]])
    else:  # A wall one slot line thick between the two rows, where the lamps stand.
        boxes = np.vstack([boxes, [[12.5, CROP[1] - 5.0, 12.9, low], [12.5, high, 12.9, CROP[3] + 5.0]]])
    grown = boxes + margin * np.array([-1.0, -1.0, 1.0, 1.0])
    return World(CROP - (0.0, CROP[1], 0.0, CROP[1]), grown - (0.0, CROP[1], 0.0, CROP[1])), margin


def first_path(job):
    kind, width, seed = job
    world, _ = shrunk(kind, width)
    return len(rrt(world, (2.0, 6.0), (23.5, 34.0), LIMIT, seed, star=False, stop_at_first=True).history)


def compute():
    saved = {}
    with ProcessPoolExecutor(5) as pool:
        trees = list(pool.map(grow, [(name, seed) for name in ORIGINAL for seed in range(SEEDS)]))
        for i, (history, path, nodes, parents) in enumerate(trees):
            name = f"{list(ORIGINAL)[i // SEEDS]}|{i % SEEDS}"
            saved[f"{name}|history"], saved[f"{name}|path"] = history.astype(np.float32), path if path is not None else np.zeros((0, 2))
            if i % SEEDS == 0:
                saved[f"{name}|nodes"], saved[f"{name}|parents"] = nodes.astype(np.float32), parents
        jobs = [(kind, width, seed) for width in WIDTHS for kind in ("slab", "lot") for seed in range(GAP_SEEDS)]
        saved["gap"] = np.array(list(pool.map(first_path, jobs, chunksize=4))).reshape(len(WIDTHS), 2, GAP_SEEDS)
    np.savez_compressed(RESULTS / "trees.npz", **saved)


def drive(car, path):
    """Start along the first piece of the path, as 03-02 does: RRT knows nothing of the way the car faces."""
    way = path[1] - path[0]
    car.put(*lot.START[:2], float(np.arctan2(way[1], way[0])))
    return slow_drive.drive(car, [(1.0, path)], speeds=(SPEED, 1.0), lookahead=LOOKAHEAD, max_time=90.0)


def measure(port):
    import town
    from bridge import Vehicle
    saved = {}
    with np.load(RESULTS / "trees.npz") as trees, town.town_world(port, lot.TOWN) as world, lot.parked(world):
        car = slow_drive.Real(Vehicle(world, frame=lot.frame(), at=(21.0, 4.0)))
        try:
            for name in ("RRT", FIXED):
                for seed in range(DRIVEN):
                    saved[f"{name}|{seed}|log"] = drive(car, trees[f"{name}|{seed}|path"])
                    saved[f"{name}|{seed}|touched"] = len(set(car.touched))
                    np.savez_compressed(RESULTS / "drives.npz", **saved)  # After every drive, so that an interruption costs only one.
        finally:
            car.remove()


def table(head, rows):
    return ["| " + " | ".join(head) + " |", "| --- " + "| ---: " * (len(head) - 1) + "|", *("| " + " | ".join(map(str, r)) + " |" for r in rows), ""]


def free_by_boxes(world):
    """Free area as rrt() computes it."""
    return float(np.prod(world.bounds[2:] - world.bounds[:2]) - np.prod(world.boxes[:, 2:] - world.boxes[:, :2], axis=1).sum())


def kink(path):
    """Largest turn between two pieces of a path [deg]."""
    way = np.diff(path, axis=0)
    way = way[np.hypot(*way.T) > 1e-6]
    yaw = np.arctan2(*way.T[::-1])
    return np.rad2deg(np.abs((np.diff(yaw) + np.pi) % (2 * np.pi) - np.pi).max())


def south_way(path):
    """Does the path go around the south end of the western rows instead of through their gap?"""
    middle = (path[:-1, 0] - 12.7) * (path[1:, 0] - 12.7) <= 0
    return bool(path[:-1][middle][0, 1] < 20.0)


def report():
    world = lot.load()
    inflated = world.inflated(MARGIN)
    with np.load(RESULTS / "trees.npz") as data:
        trees = dict(data)
    with np.load(RESULTS / "drives.npz") as data:
        real = dict(data)
    optimum = shortest_path(inflated, lot.START, lot.GOAL)
    grid = astar(inflated, lot.START, lot.GOAL, 0.5).cost
    lines, rows, ratios = ["# 수렴", "", f"최단 경로 {optimum:.2f} m. 같은 지도의 A\\* (격자 0.5 m)는 {grid:.2f} m로 {100 * (grid / optimum - 1):.1f}% 길다. 시드 {SEEDS}개, 괄호는 해를 찾은 시드의 수", ""], [], {}
    for name, before in ORIGINAL.items():
        ratios[name] = np.array([trees[f"{name}|{seed}|history"] for seed in range(SEEDS)]) / optimum
        cells = []
        for k in CHECKPOINTS:
            values = ratios[name][:, k - 1]
            cells.append(f"{np.median(values):.3f} ({np.isfinite(values).sum()})" if np.isfinite(np.median(values)) else f"없음 ({np.isfinite(values).sum()})")
        rows.append((TITLES[name], *(f"{b:.3f}" for b in before), *cells))
    lines += table(("방법", *(f"원래: {k}개" for k in CHECKPOINTS), *(f"CARLA: {k}개" for k in CHECKPOINTS)), rows)
    last = {name: r[:, -1] for name, r in ratios.items()}
    lines += [f"- 3000개에서 10~90%: RRT {np.percentile(last['RRT'], 10):.2f}~{np.percentile(last['RRT'], 90):.2f}, RRT\\* {np.percentile(last[FIXED], 10):.3f}~{np.percentile(last[FIXED], 90):.3f}",
              f"- 키운 상자의 넓이를 하나씩 빼면 빈 땅이 {free_by_boxes(inflated):.0f} m², 겹친 곳을 한 번만 빼면 {Counted(inflated).free_area:.0f} m²", ""]

    rows = []
    for name in ORIGINAL:
        first = np.array([h[np.isfinite(h)][0] if np.isfinite(h).any() else np.nan for h in ratios[name]])
        south = sum(south_way(trees[f"{name}|{seed}|path"]) for seed in range(SEEDS) if np.isfinite(first[seed]))
        rows.append((TITLES[name], f"{np.nanmedian(first):.3f}", f"{np.nanmedian(last[name][np.isfinite(first)]):.3f}", f"{np.nanmax(first - last[name]):.3f}", f"{south} / {np.isfinite(first).sum()}"))
    lines += ["시드마다 따로 본 첫 경로와 마지막 경로 (해를 찾은 시드만)", "", *table(("방법", "첫 경로 (중앙값)", "3000개에서 (중앙값)", "가장 많이 줄어든 시드", "남쪽 끝으로 돌아간 시드"), rows)]
    north = [last["RRT*"][seed] for seed in range(SEEDS) if np.isfinite(last["RRT*"][seed]) and not south_way(trees[f"RRT*|{seed}|path"])]
    lines += [f"RRT\\*(코드 그대로)에서 남쪽으로 돌아가지 않은 시드의 마지막 경로: {min(north):.2f}~{max(north):.2f}배", ""]

    boxes, low, high = rows_with_gap()
    counts, rows = trees["gap"], []
    count = lambda value: f"{value:.0f}" if value < LIMIT else f"{LIMIT} 넘음"
    for i, width in enumerate(WIDTHS):
        slab, cars = counts[i]
        rows.append((f"{width:g}", f"{shrunk('lot', width)[1]:.2f}", ORIGINAL_GAP[width], count(np.median(slab)), count(np.median(cars)), count(np.percentile(cars, 90)), f"{(cars >= LIMIT).sum()}", f"{mannwhitneyu(slab, cars).pvalue:.4f}"))
    known = (np.median(counts, axis=2) < LIMIT).all(axis=1)
    slope = lambda values: np.polyfit(np.log(WIDTHS)[known], np.log(values)[known], 1)[0]
    lines += ["# 좁은 통로", "", f"틈 {high - low:.2f} m, 두 줄의 두께 {boxes[:, 2].max() - boxes[:, 0].min():.1f} m (원래 벽은 4 m). RRT, 시드 {GAP_SEEDS}개, 최대 {LIMIT}개", "",
              *table(("남은 폭 [m]", "키운 폭 [m]", "원래: 표본 수", "예측(같은 두께의 벽)", "CARLA 주차장: 표본 수", "90 백분위", "끝내 못 찾은 시드", "예측과의 순위합 검정 p"), rows),
              f"로그-로그 기울기: 원래 (같은 폭들) {slope([ORIGINAL_GAP[w] for w in WIDTHS]):.2f}, 예측 {slope(np.median(counts[:, 0], axis=1)):.2f}, CARLA {slope(np.median(counts[:, 1], axis=1)):.2f}", ""]

    rows = []
    for name in ("RRT", FIXED):
        for seed in range(DRIVEN):
            path, log = trees[f"{name}|{seed}|path"], real[f"{name}|{seed}|log"]
            model = drive(slow_drive.Model(), path)
            rows.append((f"{name.split(',')[0]}, 시드 {seed}".replace("*", "\\*"), f"{np.hypot(*np.diff(path, axis=0).T).sum():.1f}", f"{kink(path):.0f}", f"{np.abs(model[:, 6]).max():.2f}", f"{world.body_clearance(*model[:, 1:4].T).min():+.2f}",
                         f"{np.abs(log[:, 6]).max():.2f}", f"{world.body_clearance(*log[:, 1:4].T).min():+.2f}", int(real[f"{name}|{seed}|touched"]), "예" if np.hypot(*(log[-1, 1:3] - lot.GOAL[:2])) < 1.5 else "아니오"))
    lines += ["# 차로 달리기 (Pure Pursuit, 3 m/s)", "", *table(("경로", "길이 [m]", "가장 크게 꺾인 곳 [deg]", "모델: 최대 횡오차 [m]", "모델: 차체 여유 [m]", "CARLA: 최대 횡오차 [m]", "CARLA: 차체 여유 [m]", "부딪힌 것", "목표에 도착"), rows)]
    (RESULTS / "tables.md").write_text("\n".join(lines), encoding="utf-8")
    figures(world, trees, real, ratios, counts)


def figures(world, trees, real, ratios, counts):
    from matplotlib.collections import LineCollection
    fig, axes = plt.subplots(1, 4, figsize=(16, 6.2), gridspec_kw={"width_ratios": (1, 1, 1.1, 1.1)})
    for ax, name in zip(axes, ("RRT", FIXED)):
        draw_world(ax, world)
        nodes, parents = trees[f"{name}|0|nodes"], trees[f"{name}|0|parents"]
        ax.add_collection(LineCollection(np.stack([nodes[1:], nodes[parents[1:]]], axis=1), colors=SKY, linewidths=0.5))
        ax.plot(*trees[f"{name}|0|path"].T, color=ORANGE, linewidth=2, label="planned")
        ax.plot(*real[f"{name}|0|log"][:, 1:3].T, color=BLUE, linewidth=1.5, label="driven in CARLA")
        ax.set_title(f"{name}, seed 0", fontsize=11)
        ax.legend(loc="upper center", fontsize=9)
    for name, color in (("RRT", RED), ("RRT*", SKY), (FIXED, BLUE)):
        axes[2].plot(np.arange(1, SAMPLES + 1), np.median(ratios[name], axis=0), color=color, label=name)
    axes[2].axhline(1.0, color=GRAY, linestyle="--", label="optimum")
    axes[2].set(xlabel="samples", ylabel="path length / optimum", title=f"median of {SEEDS} seeds", ylim=(0.95, 2.2))
    for values, color, label in ((np.median(counts[:, 1], axis=1), BLUE, "parked cars"), (np.median(counts[:, 0], axis=1), ORANGE, "solid walls, same thickness"), ([ORIGINAL_GAP[w] for w in WIDTHS], GRAY, "topic 03-03, 4 m wall")):
        axes[3].loglog(WIDTHS, values, "o-", color=color, label=label)
    axes[3].set(xlabel="width left in the gap [m]", ylabel="samples until first path", title="narrow passage", xticks=WIDTHS, xticklabels=[f"{w:g}" for w in WIDTHS])
    axes[3].minorticks_off()
    for ax in axes[2:]:
        ax.grid(alpha=0.3, which="both")
        ax.legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(RESULTS / "trees.png", dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    parser.add_argument("--plan", action="store_true", help="grow the trees again; needs no server")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if args.plan or not (RESULTS / "trees.npz").exists():
        compute()
    if args.plan:
        sys.exit()
    if not args.replot:
        measure(args.port)
    report()
