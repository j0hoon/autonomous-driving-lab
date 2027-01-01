import pathlib
import sys
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[2]
sys.path[:0] = [str(ROOT / "03_planning" / "01_astar"), str(ROOT / "02_control" / "02_pure_pursuit")]

from adlab.animation import Car, save_gif
from adlab.path import Path
from adlab.simulation import metrics, simulate
from adlab.vehicle import State, VehicleParams
from adlab.world import TWO_WALLS_GOAL, TWO_WALLS_START, draw_world, two_walls
from astar import astar
from hybrid_astar import RADIUS, hybrid_astar
from pure_pursuit import PurePursuit

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED = "#6B7280", "#2563EB", "#EA580C", "#DC2626"
SPEED, LOOKAHEAD = 3.0, 3.0
PARAMS = VehicleParams()
FACING_WALL = (5.0, 5.0, np.pi)


def search_experiment():
    world = two_walls()
    cases = [("정방향 출발, 직선거리 h", TWO_WALLS_START, True, False), ("정방향 출발, 장애물 인식 h", TWO_WALLS_START, True, True),
             ("벽을 보고 출발, 후진 금지", FACING_WALL, False, True), ("벽을 보고 출발, 후진 허용", FACING_WALL, True, True)]
    rows, results = [], []
    for name, start, reverse, heuristic in cases:
        begin = time.perf_counter()
        result = hybrid_astar(world, start, TWO_WALLS_GOAL, reverse, heuristic)
        elapsed = time.perf_counter() - begin
        results.append(result)
        if result is None:
            rows.append(f"| {name} | 해 없음 | - | - | {elapsed:.2f} |")
        else:
            clearance = world.car_clearance(*result.poses.T).min()
            rows.append(f"| {name} | {len(result.expanded)} | {result.length:.1f} | {clearance:.2f} | {elapsed:.2f} |")

    fig, axes = plt.subplots(1, 3, figsize=(14, 3.8))
    titles = ["straight-line h", "obstacle-aware h", "facing the wall, reverse"]
    for ax, title, result in zip(axes, titles, (results[0], results[1], results[3])):
        draw_world(ax, world)
        ax.scatter(*result.expanded[:, :2].T, s=3, color="#93C5FD")
        ax.plot(*result.poses[:, :2].T, color=ORANGE, linewidth=2)
        ax.set_title(f"{title}: {len(result.expanded)} expanded")
    fig.tight_layout()
    fig.savefig(RESULTS / "search.png", dpi=150)
    plt.close(fig)
    return ["| 조건 | 확장한 노드 | 경로 길이 [m] | 최소 여유 [m] | 시간 [s] |", "| --- | ---: | ---: | ---: | ---: |", *rows]


def turning_space_experiment():
    """Face the left wall from different distances and check when a forward-only plan exists."""
    rows = []
    for x in np.arange(6.0, 7.6, 0.2):
        result = hybrid_astar(two_walls(), (x, 5.0, np.pi), TWO_WALLS_GOAL, allow_reverse=False)
        rows.append(f"| {x:.1f} | {'없음' if result is None else '있음'} |")
    return ["| 벽까지의 거리 [m] | 전진만으로 찾은 해 |", "| ---: | --- |", *rows]


def tracking_experiment():
    world = two_walls()
    grid = astar(world.inflated(2.0), TWO_WALLS_START, TWO_WALLS_GOAL, 0.5).path
    hybrid = hybrid_astar(world, TWO_WALLS_START, TWO_WALLS_GOAL, allow_reverse=False).poses
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    rows = []
    for ax, name, points in zip(axes, ("A*", "Hybrid A*"), (grid, hybrid[:, :2])):
        path = Path.from_xy(*points.T)
        start = State(x=TWO_WALLS_START[0], y=TWO_WALLS_START[1], yaw=path.yaw[0], v=SPEED)
        log = simulate(PurePursuit(PARAMS.wheelbase, LOOKAHEAD), path, start, PARAMS, end_margin=3.0)
        result = metrics(log)
        clearance = world.car_clearance(log.x, log.y, log.yaw).min()
        rows.append(f"| {name} | {path.s[-1]:.1f} | {result['lateral_rms_m']:.3f} | {result['lateral_max_m']:.3f} "
                    f"| {clearance:.2f} |")
        draw_world(ax, world)
        ax.plot(path.x, path.y, "--", color=GRAY, label="planned")
        ax.plot(log.x, log.y, color=BLUE, label="driven")
        ax.set_title(f"{name}: max lateral error {result['lateral_max_m']:.2f} m")
        ax.legend(loc="lower right")
    fig.tight_layout()
    fig.savefig(RESULTS / "tracking.png", dpi=150)
    plt.close(fig)
    return ["| 경로 | 길이 [m] | 횡오차 RMS [m] | 최대 횡오차 [m] | 주행 중 최소 여유 [m] |",
            "| --- | ---: | ---: | ---: | ---: |", *rows]


def animation():
    """Two heuristics search at the same pace, then the car drives the path that was found."""
    world, titles = two_walls(), ["straight-line h", "obstacle-aware h"]
    results = [hybrid_astar(world, TWO_WALLS_START, TWO_WALLS_GOAL, True, aware) for aware in (False, True)]
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.7))
    artists = []
    for ax in axes:
        draw_world(ax, world)
        Car(ax, RED).set(*TWO_WALLS_GOAL)
        artists.append((ax.plot([], [], ".", color="#93C5FD", markersize=2, zorder=0)[0],
                        ax.plot([], [], color=ORANGE, linewidth=2)[0], Car(ax, BLUE)))
    pace = max(len(result.expanded) for result in results) // 50 + 1

    def draw(k):
        for ax, title, result, (dots, line, car) in zip(axes, titles, results, artists):
            shown, needed = min(k * pace, len(result.expanded)), len(result.expanded) // pace + 1
            dots.set_data(*result.expanded[:shown, :2].T)
            line.set_data(*(result.poses[:, :2].T if k >= needed else ([], [])))
            car.set(*result.poses[min(max(k - needed, 0) * len(result.poses) // 40, len(result.poses) - 1)])
            ax.set_title(f"{title}: {shown} poses expanded", fontsize=10)

    save_gif(fig, draw, range(95), RESULTS / "animation.gif")


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = [f"최소 회전 반지름 {RADIUS:.2f} m", "", "## 탐색 조건", "", *search_experiment(), "",
              "## 전진만으로 돌아 나오는 데 필요한 공간", "", *turning_space_experiment(), "",
              "## Pure Pursuit 추종 (3 m/s, 전방 주시 거리 3 m)", "", *tracking_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
