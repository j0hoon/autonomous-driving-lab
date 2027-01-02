"""A* of topic 03-01 in a parking lot of CARLA and on the lanes of a CARLA city. `--replot` needs no server."""
import argparse
import pathlib
import sys
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = pathlib.Path(__file__).parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent / "02_hybrid_astar"), str(ROOT / "03_planning" / "01_astar"), str(ROOT / "08_carla")]

import lane_graph
import lot
import slow_drive
from adlab.path import Path
from adlab.simulation import CONTROL_DT
from adlab.world import draw_world
from astar import astar, euclidean, octile, zero
from pure_pursuit import PurePursuit
from twin import Compensated

RESULTS = HERE / "results"
GRAY, BLUE, ORANGE, RED, GREEN, SKY = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669", "#93C5FD"
MARGIN, RESOLUTION = 2.0, 0.5  # As in topic 03-01.
MARGINS, SPEED, LOOKAHEAD = (1.2, 1.6, 2.0), 3.0, 3.0
CASES = [("Dijkstra (h = 0)", zero, 1.0), ("Euclidean", euclidean, 1.0), ("Octile", octile, 1.0),
         ("Octile, w = 1.5", octile, 1.5), ("Octile, w = 3", octile, 3.0), ("Octile, w = 10", octile, 10.0)]
ORIGINAL = {"Dijkstra (h = 0)": (6906, 1.000), "Euclidean": (4611, 1.000), "Octile": (4464, 1.000),
            "Octile, w = 1.5": (3726, 1.019), "Octile, w = 3": (1555, 1.032), "Octile, w = 10": (1203, 1.170)}  # results/tables.md of 03-01.
CITY, PAIRS = "Town05_Opt", 200
ROUTE = ((-47.0, -60.0), (-128.0, 45.0))  # Near these points the driven route starts and ends.
CITY_SPEED, CITY_ACCEL = 8.0, 2.0  # Speed on the route, and the lateral acceleration allowed in its bends.


def taut(world, start, goal, stretch=lambda dx, dy: np.hypot(dx, dy)):
    """Shortest way among the boxes with turns only at their corners. `stretch` measures one straight piece."""
    corners = world.boxes[:, [0, 1, 0, 3, 2, 1, 2, 3]].reshape(-1, 2)
    points = np.vstack([start[:2], goal[:2], corners[world.is_free(*corners.T)]])
    cost, done = np.full(len(points), np.inf), np.zeros(len(points), dtype=bool)
    cost[0] = 0.0
    while not done[1]:
        i = int(np.argmin(np.where(done, np.inf, cost)))
        done[i] = True
        reach = world.segments_free(points[i], points)
        cost = np.where(reach, np.minimum(cost, cost[i] + stretch(*np.abs(points - points[i]).T)), cost)
    return float(cost[1])


def grid_length(dx, dy):
    """Equation (5) of 03-01: what eight directions make of a straight piece."""
    return np.maximum(dx, dy) + (np.sqrt(2.0) - 1.0) * np.minimum(dx, dy)


def grid_path(margin, world=None):
    return astar((world or lot.load()).inflated(margin), lot.START, lot.GOAL, RESOLUTION)


def drive_grid(car, margin):
    points = grid_path(margin).path
    car.put(points[0, 0], points[0, 1], lot.START[2])
    return slow_drive.drive(car, [(1.0, points)], speeds=(SPEED, 1.0), lookahead=LOOKAHEAD)


def scan(world):
    """What a lidar sees of the lot from five places, between 0.3 m and 1.5 m above the ground."""
    import carla
    import queue
    blueprint = world.get_blueprint_library().find("sensor.lidar.ray_cast")
    for key, value in dict(channels=32, range=40, points_per_second=400000, rotation_frequency=20, upper_fov=5, lower_fov=-25,
                           dropoff_general_rate=0, noise_stddev=0).items():
        blueprint.set_attribute(key, str(value))
    found = []
    for x, y in ((3.0, 15.0), (3.0, 50.0), (22.0, 32.0), (40.0, 15.0), (40.0, 50.0)):
        at = lot.ORIGIN + (x, y)
        sensor, answers = world.spawn_actor(blueprint, carla.Transform(carla.Location(at[0], -at[1], lot.GROUND + 1.8))), queue.Queue()
        sensor.listen(answers.put)
        for _ in range(3):
            world.tick()
            data = answers.get(timeout=10.0)
        points = np.frombuffer(data.raw_data, np.float32).reshape(-1, 4)
        sensor.stop()
        sensor.destroy()
        points = np.column_stack([x + points[:, 0], y - points[:, 1], 1.8 + points[:, 2]])
        inside = (points[:, :2] > 0.3).all(axis=1) & (points[:, :2] < lot.SIZE - 0.3).all(axis=1) & (np.abs(points[:, 2] - 0.9) < 0.6)
        found.append(points[inside, :2])
    return np.concatenate(found)


def route_path(graph, route):
    return lane_graph.smooth(graph.nodes[route.path])


def city_ends(graph):
    return [int(np.argmin(np.hypot(*(graph.nodes - p).T))) for p in ROUTE]


def speed_plan(path):
    """Slow enough for every bend, with braking before it."""
    v = np.minimum(CITY_SPEED, np.sqrt(CITY_ACCEL / np.maximum(np.abs(path.curvature), 1e-6)))
    v[-1] = 0.3
    for i in range(len(v) - 2, -1, -1):
        v[i] = min(v[i], np.sqrt(v[i + 1]**2 + 2.0 * 1.5 * (path.s[i + 1] - path.s[i])))
    return v


def drive_route(car, path, max_time=150.0):
    """Follow a lane route with the Pure Pursuit that 08-02-06 tuned for this car."""
    wanted, rows = speed_plan(path), []
    steering = Compensated(PurePursuit(slow_drive.CAR.wheelbase, 5.0))
    car.put(path.x[0], path.y[0], path.yaw[0])
    for k in range(round(max_time / CONTROL_DT)):
        state = car.state()
        i = path.nearest_index(state)
        if path.s[i] > path.s[-1] - 6.0:
            break
        rows.append((k * CONTROL_DT, state.x, state.y, state.yaw, state.v, car.wheel_angle(), path.errors(state)[0], 0))
        car.car.ask(float(np.clip(1.5 * (wanted[min(i + 5, len(wanted) - 1)] - state.v), -3.0, 2.0)), steering(state, path)[1])
        car.advance()
    return np.array(rows)


def measure_lot(port):
    import town
    from bridge import Vehicle
    with town.town_world(port, lot.TOWN) as world, lot.parked(world) as boxes:
        np.savez_compressed(lot.FILE, boxes=boxes, points=scan(world).astype(np.float32))
        car = slow_drive.Real(Vehicle(world, frame=lot.frame(), at=lot.START[:2]))
        try:
            drives = {}
            for margin in MARGINS:
                drives[f"drive_{margin}"] = drive_grid(car, margin)
                drives[f"touched_{margin}"] = len(set(car.touched))
        finally:
            car.remove()
    np.savez_compressed(RESULTS / "drives.npz", **drives)


def measure_city(port):
    import town
    from bridge import Frame, Vehicle
    with town.town_world(port, CITY) as world:
        graph = lane_graph.read(world.get_map())
        np.savez_compressed(RESULTS / "city.npz", nodes=graph.nodes, edges=graph.edges)
        path = route_path(graph, lane_graph.search(graph, graph.links(), *city_ends(graph)))
        car = slow_drive.Real(Vehicle(world, frame=Frame(0.0, 0.0), at=(path.x[0], path.y[0])))
        try:
            np.savez_compressed(RESULTS / "route.npz", drive=drive_route(car, path), touched=len(car.touched))
        finally:
            car.remove()


def load_city():
    with np.load(RESULTS / "city.npz") as data:
        return lane_graph.Graph(data["nodes"], data["edges"])


def table(head, rows):
    return ["| " + " | ".join(head) + " |", "| --- " + "| ---: " * (len(head) - 1) + "|", *("| " + " | ".join(map(str, r)) + " |" for r in rows), ""]


def report_lot():
    world = lot.load()
    with np.load(lot.FILE) as data:
        points = data["points"].astype(float)
    outside = np.maximum(world.distance(*points.T), 0.0)
    lines = ["# 지도", "", f"- 상자 {len(world.boxes)}개. 라이다 점 {len(points)}개에서 가장 가까운 상자까지의 거리: 95%가 {100 * np.percentile(outside, 95):.0f} cm 안, 20 cm를 넘는 점 {100 * np.mean(outside > 0.2):.1f}%", ""]

    inflated, results, rows = world.inflated(MARGIN), {}, []
    for name, heuristic, weight in CASES:
        results[name] = astar(inflated, lot.START, lot.GOAL, RESOLUTION, heuristic, weight)
    most, best = len(results[CASES[0][0]].expanded), results[CASES[0][0]].cost
    for name, _, weight in CASES:
        before, ratio = ORIGINAL[name]
        rows.append((name, before, f"{before / 6906:.2f}", f"{ratio:.3f}", f"≤ {weight:g}", len(results[name].expanded),
                     f"{len(results[name].expanded) / most:.2f}", f"{results[name].cost / best:.3f}"))
    lines += ["# 휴리스틱과 탐색량 (주차장, 격자 0.5 m, 장애물을 2 m 키움)", "",
              *table(("휴리스틱", "원래: 확장한 칸", "Dijkstra 대비", "원래: 최적 대비 비용", "예측: 비용", "CARLA: 확장한 칸", "Dijkstra 대비", "CARLA: 최적 대비 비용"), rows)]

    shortest, predicted, rows = taut(inflated, lot.START, lot.GOAL), taut(inflated, lot.START, lot.GOAL, grid_length), []
    for resolution in (1.0, 0.5, 0.25, 0.125):
        found = astar(inflated, lot.START, lot.GOAL, resolution, zero)
        rows.append((f"{resolution:g}", f"{predicted:.2f}", f"{found.cost:.2f}", f"{found.cost / shortest:.3f}", len(found.expanded)))
    lines += ["# 격자 크기", "", f"장애물 모서리를 잇는 정확한 최단 거리 {shortest:.2f} m, 8방향 식으로 늘린 예측 {predicted:.2f} m (비율 {predicted / shortest:.3f})", "",
              *table(("격자 크기 [m]", "예측 길이 [m]", "격자 경로 [m]", "최단 대비", "Dijkstra가 확장한 칸"), rows)]

    rows, drives, touched = [], {}, {}
    with np.load(RESULTS / "drives.npz") as data:
        for margin in MARGINS:
            drives[margin], touched[margin] = data[f"drive_{margin}"], int(data[f"touched_{margin}"])
            cells = []
            for log in (drive_grid(slow_drive.Model(), margin), drives[margin]):
                cells += [f"{np.abs(log[:, 6]).max():.2f}", f"{world.body_clearance(*log[:, 1:4].T).min():.2f}"]
            points = grid_path(margin, world).path
            rows.append((f"{margin:g}", f"{grid_path(margin, world).cost:.1f}", f"{world.distance(*points.T).min():.2f}", *cells, touched[margin]))
    lines += ["# 격자 경로를 차로 달리기 (Pure Pursuit, 3 m/s, 전방 주시 거리 3 m)", "",
              *table(("장애물을 키운 폭 [m]", "경로 길이 [m]", "경로에서 장애물까지 [m]", "모델: 최대 횡오차 [m]", "모델: 차체 여유 [m]", "CARLA: 최대 횡오차 [m]", "CARLA: 차체 여유 [m]", "CARLA: 부딪힌 것"), rows)]
    rows, points = [], grid_path(MARGIN, world).path
    for speed in (1.0, 3.0):
        for lookahead in (2.0, 3.0, 4.0):
            car = slow_drive.Model()
            car.put(*points[0], lot.START[2])
            log = slow_drive.drive(car, [(1.0, points)], speeds=(speed, 1.0), lookahead=lookahead)
            rows.append((f"{speed:g}", f"{lookahead:g}", f"{np.abs(log[:, 6]).max():.2f}", f"{world.body_clearance(*log[:, 1:4].T).min():.2f}"))
    lines += ["## 천천히 달리거나 더 멀리 보면 (모델, 2 m 키운 경로)", "", *table(("속도 [m/s]", "전방 주시 거리 [m]", "최대 횡오차 [m]", "차체 여유 [m]"), rows)]
    figure_lot(world, results, drives)
    return lines


def figure_lot(world, results, drives):
    fig, axes = plt.subplots(1, 4, figsize=(15, 6.2))
    for ax, name in zip(axes, ("Dijkstra (h = 0)", "Octile", "Octile, w = 3")):
        draw_world(ax, world)
        ax.scatter(*results[name].expanded.T, s=2, color=SKY)
        ax.plot(*results[name].path.T, color=ORANGE, linewidth=2)
        ax.set_title(f"{name}: {len(results[name].expanded)} expanded", fontsize=11)
    draw_world(axes[3], world)
    path, log = grid_path(MARGIN, world).path, drives[MARGIN]
    axes[3].plot(*path.T, "--", color=GRAY, label="A* path")
    axes[3].plot(log[:, 1], log[:, 2], color=BLUE, label="driven in CARLA")
    for k in range(0, len(log), 60):
        x, y, yaw = log[k, 1:4]
        a, b = np.array([(-lot.REAR, -1), (lot.FRONT, -1), (lot.FRONT, 1), (-lot.REAR, 1), (-lot.REAR, -1)]).T
        axes[3].plot(x + a * np.cos(yaw) - b * np.sin(yaw), y + a * np.sin(yaw) + b * np.cos(yaw), color=BLUE, linewidth=0.7)
    axes[3].set_title(f"max lateral error {np.abs(log[:, 6]).max():.2f} m", fontsize=11)
    axes[3].legend(loc="lower center", fontsize=9)
    fig.tight_layout()
    fig.savefig(RESULTS / "lot.png", dpi=110)
    plt.close(fig)


def report_city():
    graph = load_city()
    links, loose = graph.links(), graph.links(both_ways=True)
    names, weights = ("Dijkstra (h = 0)", "직선거리", "직선거리, w = 1.5", "직선거리, w = 3"), (0.0, 1.0, 1.5, 3.0)
    rng, rows, ratios, missing = np.random.default_rng(0), [], [], 0
    while len(rows) < PAIRS:
        start, goal = (int(k) for k in rng.integers(len(links), size=2))
        if np.hypot(*(graph.nodes[start] - graph.nodes[goal])) < 50.0:
            continue
        found = [lane_graph.search(graph, links, start, goal, w) for w in weights]
        if found[0] is None:
            missing += 1
            continue
        rows.append([(len(one.expanded), one.cost / found[0].cost) for one in found])
        ratios.append(found[0].cost / lane_graph.search(graph, loose, start, goal).cost)
    data = np.array(rows)
    share = data[:, :, 0] / data[:, :1, 0]
    span = lambda v: f"{np.median(v):.2f} ({np.percentile(v, 10):.2f}~{np.percentile(v, 90):.2f})"
    lines = [f"# 차로 그래프 ({CITY.split('_')[0]}, 마디 {len(graph.nodes)}개, 무작위 출발과 목표 {PAIRS}쌍)", "",
             *table(("휴리스틱", "확장한 마디 (중앙값)", "Dijkstra 대비 (10~90%)", "비용 비율의 최댓값", "상한 w"),
                    [(name, f"{np.median(data[:, i, 0]):.0f}", span(share[:, i]), f"{data[:, i, 1].max():.3f}", f"{max(weights[i], 1.0):g}") for i, name in enumerate(names)]),
             f"- 길이 없는 쌍 {missing}개는 뺐다",
             f"- 차로의 방향을 지킨 경로는 방향을 무시한 경로보다 {span(np.array(ratios))}배 길다. 10% 넘게 긴 쌍 {100 * np.mean(np.array(ratios) > 1.1):.0f}%", ""]
    start, goal = city_ends(graph)
    found, wrong, blind = (lane_graph.search(graph, links, start, goal), lane_graph.search(graph, loose, start, goal), lane_graph.search(graph, links, start, goal, 0.0))
    legal = {tuple(e) for e in graph.edges.tolist()}
    steps = [(a, b) for a, b in zip(wrong.path, wrong.path[1:])]
    against = sum(np.hypot(*(graph.nodes[a] - graph.nodes[b])) for a, b in steps if (a, b) not in legal)
    path = route_path(graph, found)
    with np.load(RESULTS / "route.npz") as data:
        log, touched = data["drive"], int(data["touched"])
    lines += ["# 달린 경로", "", f"- 차로 그래프의 A\\*: {found.cost:.0f} m, 확장한 마디 {len(found.expanded)}개 (Dijkstra {len(blind.expanded)}개)",
              f"- 방향을 무시하면 {wrong.cost:.0f} m. 그중 {against:.0f} m가 역주행이다",
              f"- CARLA 주행: 횡오차 RMS {100 * np.sqrt(np.mean(log[:, 6]**2)):.1f} cm, 최대 {100 * np.abs(log[:, 6]).max():.0f} cm, 평균 속도 {path.s[-1] / log[-1, 0]:.1f} m/s, 충돌 {touched}번", ""]
    fig, axes = plt.subplots(1, 3, figsize=(15, 5))
    for ax, one, title in zip(axes, (blind, found, wrong), ("Dijkstra", "A*, straight-line h", "lane direction ignored")):
        ax.scatter(*graph.nodes.T, s=0.5, color="#D1D5DB")
        ax.scatter(*graph.nodes[one.expanded].T, s=3, color=SKY)
        ax.plot(*graph.nodes[one.path].T, color=ORANGE if one is not wrong else RED, linewidth=2.5)
        ax.plot(*graph.nodes[start], "o", color=GREEN)
        ax.plot(*graph.nodes[goal], "o", color=RED)
        ax.set(aspect="equal", xlim=(-280, 220), ylim=(-215, 215), xlabel="x [m]", title=f"{title}: {len(one.expanded)} expanded, {one.cost:.0f} m")
    fig.tight_layout()
    fig.savefig(RESULTS / "roads.png", dpi=110)
    plt.close(fig)
    return lines


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    parser.add_argument("--part", choices=("lot", "city", "all"), default="all", help="which half to measure")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        if args.part != "city":
            measure_lot(args.port)
        if args.part != "lot":
            measure_city(args.port)
    if args.replot or args.part == "all":
        (RESULTS / "tables.md").write_text("\n".join(report_lot() + report_city()), encoding="utf-8")
