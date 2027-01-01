import heapq
from dataclasses import dataclass

import numpy as np

from adlab.world import World

STRAIGHT = [(1, 0), (-1, 0), (0, 1), (0, -1)]
DIAGONAL = [(1, 1), (1, -1), (-1, 1), (-1, -1)]


@dataclass(frozen=True)
class Result:
    path: np.ndarray
    cost: float
    expanded: np.ndarray


def euclidean(dx, dy):
    return np.hypot(dx, dy)


def octile(dx, dy):
    dx, dy = abs(dx), abs(dy)
    return max(dx, dy) + (np.sqrt(2.0) - 1.0) * min(dx, dy)


def zero(dx, dy):
    return 0.0


def astar(world: World, start, goal, resolution, heuristic=octile, weight=1.0, moves=STRAIGHT + DIAGONAL):
    """Search the grid whose node (i, j) sits at (i, j) * resolution. f = g + weight * h."""
    columns, rows = (np.floor(world.bounds[2:] / resolution).astype(int) + 1)
    gx, gy = np.meshgrid(np.arange(columns) * resolution, np.arange(rows) * resolution, indexing="ij")
    free = world.is_free(gx, gy)
    start, goal = (tuple(np.round(np.array(p[:2]) / resolution).astype(int).tolist()) for p in (start, goal))
    steps = [(dx, dy, float(np.hypot(dx, dy))) for dx, dy in moves]

    cost, parent, closed, order = {start: 0.0}, {start: None}, set(), []
    queue = [(0.0, 0, start)]
    count = 0
    while queue:
        _, _, node = heapq.heappop(queue)
        if node in closed:
            continue
        closed.add(node)
        order.append(node)
        if node == goal:
            break
        for dx, dy, length in steps:
            i, j = node[0] + dx, node[1] + dy
            if not (0 <= i < columns and 0 <= j < rows) or not free[i, j]:
                continue
            if dx and dy and not (free[i, node[1]] and free[node[0], j]):
                continue
            new = cost[node] + length
            if new < cost.get((i, j), np.inf) - 1e-12:
                cost[i, j], parent[i, j] = new, node
                count -= 1
                heapq.heappush(queue, (new + weight * heuristic(goal[0] - i, goal[1] - j), count, (i, j)))
    if goal not in closed:
        return None
    path = [goal]
    while parent[path[-1]] is not None:
        path.append(parent[path[-1]])
    return Result(np.array(path[::-1]) * resolution, cost[goal] * resolution, np.array(order) * resolution)
