"""Hybrid A* of topic 03-02 in a full parking lot of CARLA, driven forwards and backwards.

`--plan` searches and saves the plans, `--port` drives them, `--replot` makes tables and figures from what is saved.
"""
import argparse
import pathlib
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = pathlib.Path(__file__).parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent / "01_astar"), str(ROOT / "03_planning" / "01_astar")]

import lot
import parking
import slow_drive
from adlab.world import TWO_WALLS_GOAL, TWO_WALLS_START, draw_world, two_walls
from astar import astar

RESULTS = HERE / "results"
GRAY, BLUE, ORANGE, RED, GREEN, SKY = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669", "#93C5FD"
HALF_TURN, UP, DOWN = np.pi, np.pi / 2, -np.pi / 2
SPEEDS, CRUISE, SAFETY = (1.5, 1.0), 3.0, 0.25  # Forwards and backwards while parking, speed of 03-02, and the extra room of the repaired plans.
FILMED = "가운데 통로, 남쪽으로"  # Start of the filmed parking.
LOOKAHEAD = 1.5  # For parking. Chosen on the model with `--tune`; 03-02 used 3 m.
SLOT = (*(lot.slot_middle(*lot.TARGET) + ((lot.FRONT - lot.REAR) / 2.0, 0.0)), HALF_TURN)  # Nose towards the middle aisle.
STRAIGHT = 2.5  # The repaired plans end with this much straight reversing [m].
STARTS = {"서쪽 통로": lot.START, "가운데 통로, 북쪽으로": (22.2, 36.0, UP), "가운데 통로, 남쪽으로": (21.5, 59.0, DOWN), "동쪽 통로": (40.0, 32.0, UP)}
AISLES, PAIRS, LIMIT = (3.0, 22.0, 40.0), 30, 12000  # Middle of the three aisles; random starts and goals for the heuristics, and when to give up.
HEURISTICS = ("직선거리", "벽을 아는 거리표 (원래)", "차의 폭을 넣은 거리표")
STRIP, DISTANCES, TRIED = 4.0, np.arange(6.6, 8.21, 0.2), (7.0, 7.2, 7.4, 7.6, 7.8)  # Facing the west fence this far from the south one.
AFTER_TURN = (3.0, 30.0, UP)
NEED = float(np.hypot(parking.RADIUS, lot.DISC_OFFSETS[-1]) + lot.DISC_RADIUS)  # Equation (6) of 03-02 with this car's discs.
NEED_BODY = float(np.hypot(parking.RADIUS + lot.HALF_WIDTH, lot.FRONT))  # The same for the outer front corner of the body.


def jobs():
    """Name -> (start, goal, extra margin, options)."""
    plans = {"straight h": (lot.START, lot.GOAL, 0.0, dict(obstacle_heuristic=False, max_expansions=15000)),
             "aware h": (lot.START, lot.GOAL, 0.0, {}), "wide h": (lot.START, lot.GOAL, 0.0, dict(wide=True)), "forward": (lot.START, lot.GOAL, 0.0, dict(allow_reverse=False)),
             "forward safe": (lot.START, lot.GOAL, SAFETY, dict(allow_reverse=False)),
             "park original": (lot.START, SLOT, 0.0, dict(max_expansions=8000)),
             "fence, reverse": ((5.0, STRIP, HALF_TURN), AFTER_TURN, SAFETY, {})}
    for kind, options in (("straight", dict(obstacle_heuristic=False)), ("aware", {})):
        plans[f"walls {kind}"] = (TWO_WALLS_START, TWO_WALLS_GOAL, 0.0, options)  # This car on the map of 03-02.
    for name, start in STARTS.items():
        for margin in (0.0, SAFETY):
            plans[f"park {name} {margin}"] = (start, SLOT, margin, dict(backwards_end=True))
    for d in DISTANCES:
        plans[f"fence {d:.1f}"] = ((d, STRIP, HALF_TURN), AFTER_TURN, 0.0, dict(allow_reverse=False))
    return plans


def solve(name):
    start, goal, margin, options = jobs()[name]
    begin = time.perf_counter()
    repaired = goal == SLOT and margin > 0.0
    world = lot.Lot(*vars(two_walls()).values()) if name.startswith("walls") else lot.load()
    found = parking.plan(world.inflated(margin) if margin else world, start, before_slot(0.0) if repaired else goal, **options)
    seconds = time.perf_counter() - begin
    if found is None:
        return name, None, None, seconds
    poses = np.vstack([found.poses, [before_slot(s) for s in np.linspace(0.05, STRAIGHT, 50)]]) if repaired else found.poses
    return name, poses, found.expanded, seconds


def before_slot(s):
    """Pose on the straight into the slot, s metres after its beginning."""
    x, y, yaw = SLOT
    return x + (STRAIGHT - s) * np.cos(yaw), y + (STRAIGHT - s) * np.sin(yaw), yaw


def pairs():
    """Starts and goals in different aisles, either way round."""
    rng, world, found = np.random.default_rng(0), lot.load(), []
    while len(found) < PAIRS:
        a, b = rng.choice(3, 2, replace=False)
        poses = [(AISLES[k] + rng.uniform(-0.5, 0.5), rng.uniform(8.0, 56.0), rng.choice((UP, DOWN))) for k in (a, b)]
        if min(world.car_clearance(*pose) for pose in poses) > 0.2:
            found.append(poses)
    return found


def solve_pair(job):
    (start, goal), kind = job
    found = parking.plan(lot.load(), start, goal, obstacle_heuristic=kind > 0, wide=kind == 2, max_expansions=LIMIT)
    return (np.nan, np.nan) if found is None else (len(found.expanded), found.length)


def compare_heuristics():
    """Nodes and lengths for every pair, with each of HEURISTICS."""
    with ProcessPoolExecutor(5) as pool:
        found = list(pool.map(solve_pair, [(pair, kind) for pair in pairs() for kind in range(len(HEURISTICS))]))
    np.save(RESULTS / "heuristics.npy", np.array(found).reshape(-1, len(HEURISTICS), 2))


def make_plans():
    saved = {}
    with ProcessPoolExecutor(5) as pool:
        for name, poses, expanded, seconds in pool.map(solve, sorted(jobs(), key=lambda n: n not in ("walls straight", "park original"))):
            saved[f"{name}|seconds"] = seconds
            if poses is not None:
                saved[f"{name}|poses"], saved[f"{name}|expanded"] = poses, expanded.astype(np.float32)
            print(name, "none" if poses is None else len(expanded), f"{seconds:.1f} s", flush=True)
    np.savez_compressed(RESULTS / "plans.npz", **saved)


def load_plans():
    with np.load(RESULTS / "plans.npz") as data:
        return {name: {key: data[f"{name}|{key}"] for key in ("poses", "expanded", "seconds") if f"{name}|{key}" in data} for name in jobs()}


def drives(plans):
    """Name -> (pose to start from, legs, options): everything that is driven, by the model and in CARLA."""
    world = lot.load()
    grid = astar(world.inflated(2.0), lot.START, lot.GOAL, 0.5).path
    cruise, slow = dict(speeds=(CRUISE, 1.0), lookahead=3.0), dict(speeds=SPEEDS, lookahead=LOOKAHEAD)
    todo = {"A*": (lot.START, [(1.0, grid)], cruise)}
    for name, one in plans.items():
        if "poses" in one and (name.startswith(("forward", "fence, ")) or name.startswith("park ")):
            todo[name] = (tuple(one["poses"][0]), slow_drive.legs_of(one["poses"]), cruise if name.startswith("forward") else slow)
    return todo


def full_lock(car, d):
    """From standstill, face the fence and turn right with the steering of the plan until the car runs along it."""
    car.put(d, STRIP, HALF_TURN)
    rows = []
    for k in range(400):
        state = car.state()
        rows.append((state.x, state.y, state.yaw, state.v, car.wheel_angle()))
        if k > 20 and abs(state.yaw - UP) < 0.02 or len(car.touched) > 20:
            break
        car.roll(0.0 if k < 10 else 1.0, -parking.PLAN_STEER)
    return np.array(rows)


def measure(port):
    import town
    from bridge import Vehicle
    saved = {}
    with town.town_world(port, lot.TOWN) as world, lot.parked(world):
        car = slow_drive.Real(Vehicle(world, frame=lot.frame(), at=(21.0, 4.0)))
        try:
            for name, (start, legs, options) in drives(load_plans()).items():
                car.put(*start)
                saved[f"{name}|log"] = slow_drive.drive(car, legs, max_time=90.0, **options)
                saved[f"{name}|touched"] = len(set(car.touched))
            for d in TRIED:
                saved[f"lock {d}|log"] = full_lock(car, d)
                saved[f"lock {d}|touched"] = len(car.touched) > 0
        finally:
            car.remove()
    np.savez_compressed(RESULTS / "drives.npz", **saved)


def tune():
    """Reverse out of a straight into a quarter circle and on: no part of the lot."""
    along = np.linspace(0.0, 4.0, 40)
    angle = np.linspace(0.0, np.pi / 2, 80)[1:]
    x = np.concatenate([along, 4.0 + parking.RADIUS * np.sin(angle), np.full(40, 4.0 + parking.RADIUS)])
    y = np.concatenate([0 * along, parking.RADIUS * (1 - np.cos(angle)), parking.RADIUS + np.linspace(0.1, 4.0, 40)])
    for lookahead in (1.0, 1.5, 2.0, 2.5, 3.0, 4.0):
        car = slow_drive.Model()
        car.put(0.0, 0.3, np.pi)  # 30 cm beside the path.
        log = slow_drive.drive(car, [(-1.0, np.column_stack([x, y]))], speeds=SPEEDS, lookahead=lookahead)
        late = log[log[:, 0] > 3.0]
        print(f"lookahead {lookahead}: lateral RMS {100 * np.sqrt(np.mean(log[:, 6]**2)):.1f} cm, max after 3 s {100 * np.abs(late[:, 6]).max():.1f} cm, at the end {100 * log[-1, 6]:.1f} cm, "
              f"steering rate RMS {np.rad2deg(np.sqrt(np.mean((np.diff(log[:, 5]) / 0.05)**2))):.0f} deg/s")


def table(head, rows):
    return ["| " + " | ".join(head) + " |", "| --- " + "| ---: " * (len(head) - 1) + "|", *("| " + " | ".join(map(str, r)) + " |" for r in rows), ""]


def length(poses):
    return np.hypot(*np.diff(poses[:, :2], axis=0).T).sum()


def turning_radius(log):
    """Radius of the circle through the steady part of a full-lock turn."""
    part = log[(np.abs(log[:, 2] - HALF_TURN * np.sign(log[:, 2])) > 0.3) & (log[:, 3] > 0.5)]
    a = np.column_stack([part[:, 0], part[:, 1], np.ones(len(part))])
    cx, cy, c = np.linalg.lstsq(a, (part[:, :2]**2).sum(axis=1), rcond=None)[0]
    return np.sqrt(c + (cx**2 + cy**2) / 4.0)


BODY_HALF_WIDTH = 0.925  # Half of the 1.85 m that the maker gives for the body without mirrors.


def report():
    world, plans = lot.load(), load_plans()
    with np.load(RESULTS / "drives.npz") as data:
        real = {name.split("|")[0]: (data[name], int(data[name.replace("|log", "|touched")])) for name in data if name.endswith("|log")}
    lines = [f"최소 회전 반지름 {parking.RADIUS:.2f} m (원래 4.68 m)", "", "# 벽을 아는 휴리스틱", ""]
    rows = []
    for key, name, before in (("straight h", "직선거리", (10696, 90.6)), ("aware h", HEURISTICS[1], (2071, 88.0)), ("wide h", HEURISTICS[2], ("-", "-"))):
        one = plans[key]
        rows.append((name, before[0], before[1], len(one["expanded"]) if "poses" in one else "해 없음", f"{length(one['poses']):.1f}" if "poses" in one else "-", f"{float(one['seconds']):.1f}"))
    lines += table(("휴리스틱", "원래: 확장한 노드", "경로 길이 [m]", "CARLA 주차장: 확장한 노드", "경로 길이 [m]", "시간 [s]"), rows)

    data = np.load(RESULTS / "heuristics.npy")
    found = np.isfinite(data[:, :, 0])
    nodes = data[found.all(axis=1), :, 0]
    share = nodes / nodes[:, :1]
    lines += [f"통로 사이의 무작위 출발과 목표 {len(data)}쌍 (노드 {LIMIT}개에서 포기)", "",
              *table(("휴리스틱", "찾은 쌍", "확장한 노드 (중앙값)", "직선거리 대비 (10~90%)", "직선거리보다 적게 본 쌍"),
                     [(name, int(found[:, i].sum()), f"{np.median(nodes[:, i]):.0f}", f"{np.median(share[:, i]):.2f} ({np.percentile(share[:, i], 10):.2f}~{np.percentile(share[:, i], 90):.2f})", int((share[:, i] < 1).sum()))
                      for i, name in enumerate(HEURISTICS)]),
              f"이 차로 03-02의 벽 두 개 지도를 풀면: 직선거리 {len(plans['walls straight']['expanded'])}개, 벽을 아는 거리표 {len(plans['walls aware']['expanded'])}개", ""]

    lines += ["# 돌아 나올 공간", "", f"식 (6)을 이 차의 값으로 계산하면 원판 {NEED:.2f} m, 차체 모서리 {NEED_BODY:.2f} m (원래 차는 6.70 m)", "",
              *table(("울타리까지의 거리 [m]", *(f"{d:.1f}" for d in DISTANCES)), [("전진만으로 찾은 해", *("있음" if "poses" in plans[f"fence {d:.1f}"] else "없음" for d in DISTANCES))])]
    rows = []
    for d in TRIED:
        log, touched = real[f"lock {d}"]
        rows.append((f"{d:g}", f"{d - NEED_BODY:+.2f}", f"{world.body_clearance(*log[:, :3].T).min():+.2f}", "닿음" if touched else "-", f"{turning_radius(log):.2f}" if not touched else "-"))
    lines += table(("울타리까지의 거리 [m]", "예측: 남는 거리 [m]", "CARLA: 남은 거리 [m]", "울타리에 닿음", "CARLA: 회전 반지름 [m]"), rows)

    rows, logs = [], {}
    todo = drives(plans)
    for key, name, before in (("A*", "A\\*", "1.92 / -0.10"), ("forward", "Hybrid A\\*", "0.28 / 0.59"), ("forward safe", f"Hybrid A\\*, 여유 {SAFETY} m", "-")):
        rows.append((name, before, *compare(world, todo[key], real[key])))
    lines += ["# 차가 따라갈 수 있는가 (3 m/s, 전방 주시 거리 3 m)", "",
              *table(("경로", "원래: 최대 횡오차 / 여유 [m]", "모델: 최대 횡오차 [m]", "모델: 차체 여유 [m]", "CARLA: 최대 횡오차 [m]", "CARLA: 차체 여유 [m]", "부딪힌 것"), rows)]

    lines += ["# 후진 주차", "", f"원래 코드 그대로(마지막 잇기가 전진뿐): 노드 {8000}개를 확장하고도 {'해를 찾음' if 'poses' in plans['park original'] else '해 없음'} ({float(plans['park original']['seconds']):.0f} s)", ""]
    rows = []
    for name in STARTS:
        for margin in (0.0, SAFETY):
            key = f"park {name} {margin}"
            one = plans[key]
            if "poses" not in one:
                rows.append((name, f"{margin:g}", "해 없음", *["-"] * 9))
                continue
            log, touched = real[key]
            goal, last = one["poses"][-1], log[-1]
            model = slow_drive.Model()
            model.put(*todo[key][0])
            guess = slow_drive.drive(model, todo[key][1], **todo[key][2])
            off = last[1:3] - goal[:2]
            aim = np.array([np.cos(goal[2]), np.sin(goal[2])])
            bend = lambda yaw: np.rad2deg((yaw - goal[2] + np.pi) % (2 * np.pi) - np.pi)
            rows.append((name, "고친 계획" if margin else "처음 계획", len(one["expanded"]), len(todo[key][1]), f"{length(one['poses']):.1f}", f"{100 * (off @ aim):+.0f}", f"{100 * (aim[0] * off[1] - aim[1] * off[0]):+.0f}",
                         f"{bend(guess[-1, 3]):+.1f}", f"{bend(last[3]):+.1f}", f"{world.body_clearance(*guess[:, 1:4].T).min():.2f}", f"{world.body_clearance(*log[:, 1:4].T).min():.2f}", touched))
    lines += table(("출발", "계획", "확장한 노드", "구간 수", "경로 길이 [m]", "끝의 앞뒤 오차 [cm]", "끝의 좌우 오차 [cm]", "모델: 끝의 방향 오차 [deg]", "CARLA [deg]", "모델: 차체 여유 [m]", "CARLA [m]", "부딪힌 것"), rows)
    log = real["park 동쪽 통로 0.0"][0]
    lines += [f"동쪽 통로의 처음 계획을 거울을 뺀 폭 {2 * BODY_HALF_WIDTH:.2f} m로 다시 계산한 차체 여유: {world.body_clearance(*log[:, 1:4].T, half_width=BODY_HALF_WIDTH).min():+.2f} m", ""]
    rows = []
    for lookahead in (0.8, LOOKAHEAD, 2.5):
        ends = {margin: [crooked(todo[f"park {name} {margin}"], lookahead) for name in STARTS] for margin in (0.0, SAFETY)}
        rows.append((f"{lookahead:g}", *(f"{np.mean(v):.1f} ({np.min(v):.1f}~{np.max(v):.1f})" for v in ends.values())))
    lines += ["## 전방 주시 거리와 끝의 방향 오차 (모델, 네 출발의 평균과 범위, 절댓값 [deg])", "", *table(("전방 주시 거리 [m]", "처음 계획", "고친 계획"), rows)]
    log, touched = real["fence, reverse"]
    lines += [f"울타리 5 m 앞에서 후진을 허용: 노드 {len(plans['fence, reverse']['expanded'])}개, 구간 {len(todo['fence, reverse'][1])}개, 주행 중 차체 여유 {world.body_clearance(*log[:, 1:4].T).min():.2f} m, 충돌 {touched}번", ""]
    (RESULTS / "tables.md").write_text("\n".join(lines), encoding="utf-8")
    figures(world, plans, real)


def crooked(job, lookahead):
    """How far the model's car ends up turned away from the last pose of the plan [deg]; the slot points west."""
    car = slow_drive.Model()
    car.put(*job[0])
    yaw = slow_drive.drive(car, job[1], **{**job[2], "lookahead": lookahead})[-1, 3]
    return abs(np.rad2deg((yaw - SLOT[2] + np.pi) % (2 * np.pi) - np.pi))


def compare(world, job, real):
    start, legs, options = job
    model = slow_drive.Model()
    model.put(*start)
    cells = []
    for log in (slow_drive.drive(model, legs, **options), real[0]):
        cells += [f"{np.abs(log[:, 6]).max():.2f}", f"{world.body_clearance(*log[:, 1:4].T).min():.2f}"]
    return *cells, real[1]


def outline(ax, pose, color, **style):
    x, y, yaw = pose
    a, b = np.array([(-lot.REAR, -1), (lot.FRONT - 0.6, -1), (lot.FRONT, -0.5), (lot.FRONT, 0.5), (lot.FRONT - 0.6, 1), (-lot.REAR, 1), (-lot.REAR, -1)]).T * ((1,), (1.0,))
    ax.plot(x + a * np.cos(yaw) - b * np.sin(yaw), y + a * np.sin(yaw) + b * np.cos(yaw), color=color, **style)


def figures(world, plans, real):
    fig, axes = plt.subplots(1, 4, figsize=(15, 6.2))
    for ax, key, title in zip(axes, ("straight h", "aware h"), ("straight-line h", "obstacle-aware h")):
        draw_world(ax, world)
        one = plans[key]
        if "poses" in one:
            ax.scatter(*one["expanded"][:, :2].T, s=2, color=SKY)
            ax.plot(*one["poses"][:, :2].T, color=ORANGE, linewidth=2)
        ax.set_title(f"{title}: {len(one.get('expanded', ()))} expanded", fontsize=11)
    for ax, key, title in zip(axes[2:], ("A*", "forward safe"), ("A* path", "Hybrid A* path")):
        draw_world(ax, world)
        planned = np.vstack([points for _, points in drives(plans)[key][1]])
        log = real[key][0]
        ax.plot(*planned.T, "--", color=GRAY, label="planned")
        ax.plot(log[:, 1], log[:, 2], color=BLUE, label="driven in CARLA")
        for k in range(0, len(log), 50):
            outline(ax, log[k, 1:4], BLUE, linewidth=0.6)
        ax.set_title(f"{title}: max lateral error {np.abs(log[:, 6]).max():.2f} m", fontsize=11)
        ax.legend(loc="lower center", fontsize=9)
    fig.tight_layout()
    fig.savefig(RESULTS / "search.png", dpi=110)
    plt.close(fig)

    fig, axes = plt.subplots(1, 4, figsize=(15, 5.2))
    for ax, name in zip(axes, STARTS):
        draw_world(ax, world)
        key = f"park {name} {SAFETY}"
        ax.set(xlim=(0, 42.5), ylim=(24, 64))
        if "poses" not in plans[key]:
            continue
        log, _ = real[key]
        for leg in np.unique(log[:, 7]):
            part = log[log[:, 7] == leg]
            ax.plot(part[:, 1], part[:, 2], color=BLUE if part[:, 4].mean() > 0 else ORANGE, linewidth=2)
        for k in np.linspace(0, len(log) - 1, 9).astype(int):
            outline(ax, log[k, 1:4], BLUE, linewidth=0.6)
        outline(ax, SLOT, GREEN, linewidth=2)
        ax.set_title(f"{int(log[-1, 7]) + 1} legs, {log[-1, 0]:.0f} s", fontsize=11)
    axes[0].plot([], [], color=BLUE, label="forwards")
    axes[0].plot([], [], color=ORANGE, label="backwards")
    axes[0].legend(loc="upper left", fontsize=9)
    fig.tight_layout()
    fig.savefig(RESULTS / "parking.png", dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    parser.add_argument("--plan", action="store_true")
    parser.add_argument("--heuristics", action="store_true", help="compare the two heuristics on random pairs")
    parser.add_argument("--tune", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if args.tune:
        tune()
        sys.exit()
    if args.heuristics or not (RESULTS / "heuristics.npy").exists():
        compare_heuristics()
    if args.heuristics:
        sys.exit()
    if args.plan or not (RESULTS / "plans.npz").exists():
        make_plans()
    if args.plan:
        sys.exit()
    if not args.replot:
        measure(args.port)
    report()
