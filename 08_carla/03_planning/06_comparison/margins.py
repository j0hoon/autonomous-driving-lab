"""Would a larger margin save the planners that do not know the car? Parking lot, kinematic model, Pure Pursuit tuned for this car. No server needed."""
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).parent))  # Neighbouring topics have a run.py too.

import run
from run import SAMPLES, SEEDS, Counted, astar, controller, follow, lot, rrt, slow_drive

MARGINS = (2.0, 2.3, 2.6, 2.9)


def outcome(job):
    margin, seed = job
    world = lot.load()
    grown = world.inflated(margin)
    free = all(grown.is_free(*place[:2]) for place in (lot.START, lot.GOAL))
    points = None if not free else astar(grown, lot.START, lot.GOAL, 0.5).path if seed is None else rrt(Counted(grown), lot.START, lot.GOAL, SAMPLES, seed=seed).path
    if points is None:
        return "no path"
    rows = follow(slow_drive.Model(), controller("Pure Pursuit", run.LOT_SPEED, "tuned"), np.asarray(points), world)
    return float(rows[:, 6].min())


def table(pool):
    jobs = [(margin, seed) for margin in MARGINS for seed in (None, *SEEDS)]
    answers = list(pool.map(outcome, jobs))
    lines = ["", "# 장애물을 더 크게 키우면 (모델, 이 차에 맞춘 Pure Pursuit)", "", "| 키운 크기 [m] | A\\*: 최소 여유 [m] | RRT\\*: 길을 찾은 시드 | RRT\\*: 겹치지 않고 달린 시드 |", "| ---: | ---: | ---: | ---: |"]
    for i, margin in enumerate(MARGINS):
        first, *rest = answers[i * (1 + len(SEEDS)):(i + 1) * (1 + len(SEEDS))]
        found = [x for x in rest if x != "no path"]
        lines.append(f"| {margin:g} | {'길 없음' if first == 'no path' else f'{first:.2f}' if first > 0.0 else '겹침'} | {len(found)} / {len(rest)} | {sum(x > 0.0 for x in found)} / {len(rest)} |")
    return lines


if __name__ == "__main__":
    with ProcessPoolExecutor(4) as pool:
        print("\n".join(table(pool)))
