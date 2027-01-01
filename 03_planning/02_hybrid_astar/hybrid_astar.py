import heapq
from dataclasses import dataclass

import numpy as np

from adlab.world import World
from dubins import advance, candidates, sample

RADIUS = 2.7 / np.tan(np.deg2rad(30.0))
CELL, YAW_BINS = 1.0, 24
ARC = 1.5
REVERSE_COST, STEER_CHANGE_COST = 2.0, 0.3
SHORTCUT_EVERY = 5
WORST_OCTILE = 1.0 / np.cos(np.pi / 8.0)


@dataclass(frozen=True)
class Result:
    poses: np.ndarray
    length: float
    expanded: np.ndarray


def obstacle_distance(world: World, goal):
    """Dijkstra distance to the goal on a grid, ignoring the heading and the turning radius."""
    columns, rows = np.floor(world.bounds[2:] / CELL).astype(int) + 1
    gx, gy = np.meshgrid(np.arange(columns) * CELL, np.arange(rows) * CELL, indexing="ij")
    free = world.distance(gx, gy) > 0.5
    table = np.full((columns, rows), np.inf)
    i, j = int(round(goal[0] / CELL)), int(round(goal[1] / CELL))
    table[i, j], queue = 0.0, [(0.0, i, j)]
    while queue:
        cost, i, j = heapq.heappop(queue)
        if cost > table[i, j]:
            continue
        for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]:
            a, b = i + dx, j + dy
            new = cost + CELL * np.hypot(dx, dy)
            if 0 <= a < columns and 0 <= b < rows and free[a, b] and new < table[a, b]:
                table[a, b] = new
                heapq.heappush(queue, (new, a, b))
    return table / WORST_OCTILE


def shortcut(world, pose, goal):
    """Shortest collision-free Dubins curve to the exact goal pose, or None."""
    for signs, lengths in sorted(candidates(pose, goal, RADIUS), key=lambda item: item[1].sum()):
        poses = sample(pose, signs, lengths, RADIUS)
        if world.car_clearance(*poses.T).min() > 0.0:
            return poses, lengths.sum()
    return None


def hybrid_astar(world: World, start, goal, allow_reverse=True, obstacle_heuristic=True, max_expansions=40000):
    table = obstacle_distance(world, goal) if obstacle_heuristic else None

    def heuristic(pose):
        straight = np.hypot(goal[0] - pose[0], goal[1] - pose[1])
        if table is None:
            return straight
        return max(straight, table[int(round(pose[0] / CELL)), int(round(pose[1] / CELL))] - CELL)

    def key(pose):
        return (int(round(pose[0] / CELL)), int(round(pose[1] / CELL)),
                int(round(pose[2] / (2.0 * np.pi / YAW_BINS))) % YAW_BINS)

    directions = (1.0, -1.0) if allow_reverse else (1.0,)
    primitives = [(direction, turn) for direction in directions for turn in (-1, 0, 1)]
    start = tuple(float(v) for v in start)
    nodes = [(start, None, np.array([start]), 0.0, (1.0, 0))]
    queue, closed, best, expanded = [(heuristic(start), 0)], set(), {key(start): 0.0}, []
    while queue and len(expanded) < max_expansions:
        _, index = heapq.heappop(queue)
        pose, _, _, cost, last = nodes[index]
        if key(pose) in closed:
            continue
        closed.add(key(pose))
        expanded.append(pose)
        if len(expanded) % SHORTCUT_EVERY == 1:
            found = shortcut(world, pose, goal)
            if found is not None:
                nodes.append((tuple(goal), index, found[0], cost + found[1], last))
                return _trace(nodes, expanded)
        for direction, turn in primitives:
            s = direction * np.array([0.5, 1.0, ARC])
            x, y, yaw = advance(pose, turn / RADIUS, s)
            arc = np.column_stack([x, y, np.broadcast_to(yaw, s.shape)])
            if world.car_clearance(*arc.T).min() <= 0.0:
                continue
            end = tuple(arc[-1])
            new = cost + ARC * (1.0 if direction > 0 else REVERSE_COST)
            new += STEER_CHANGE_COST * ((direction, turn) != last)
            if key(end) not in closed and new < best.get(key(end), np.inf):
                best[key(end)] = new
                nodes.append((end, index, arc, new, (direction, turn)))
                heapq.heappush(queue, (new + heuristic(end), len(nodes) - 1))
    return None


def _trace(nodes, expanded):
    pieces, index = [], len(nodes) - 1
    while index is not None:
        pieces.append(nodes[index][2])
        index = nodes[index][1]
    poses = np.concatenate(pieces[::-1])
    length = np.hypot(*np.diff(poses[:, :2], axis=0).T).sum()
    return Result(poses, float(length), np.array(expanded))
