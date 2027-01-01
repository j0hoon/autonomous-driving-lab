from dataclasses import dataclass

import numpy as np

from adlab.world import World

STEP = 5.0
GOAL_BIAS = 0.05


@dataclass(frozen=True)
class Result:
    path: np.ndarray | None
    cost: float
    history: np.ndarray
    nodes: np.ndarray
    parents: np.ndarray


def rrt(world: World, start, goal, samples, seed=0, star=True, stop_at_first=False) -> Result:
    """Grow a tree from start. star=True adds best-parent selection and rewiring."""
    rng = np.random.default_rng(seed)
    low, high = world.bounds[:2], world.bounds[2:]
    start, goal = np.array(start[:2], dtype=float), np.array(goal[:2], dtype=float)
    free_area = np.prod(high - low) - np.sum((world.boxes[:, 2] - world.boxes[:, 0])
                                             * (world.boxes[:, 3] - world.boxes[:, 1]))
    gamma = 2.0 * np.sqrt(1.5) * np.sqrt(free_area / np.pi)

    nodes, cost = np.empty((samples + 1, 2)), np.zeros(samples + 1)
    parent, children = np.full(samples + 1, -1), [[]]
    nodes[0], count = start, 1
    finish, history = [], np.full(samples, np.inf)
    for k in range(samples):
        target = goal if rng.random() < GOAL_BIAS else rng.uniform(low, high)
        distance = np.hypot(*(nodes[:count] - target).T)
        nearest = int(np.argmin(distance))
        if distance[nearest] > 1e-9:
            new = nodes[nearest] + (target - nodes[nearest]) * min(1.0, STEP / distance[nearest])
            if world.is_free(*new) and world.segments_free(new, nodes[nearest])[0]:
                best, near = nearest, np.array([], dtype=int)
                if star:
                    radius = min(STEP, gamma * np.sqrt(np.log(count + 1) / (count + 1)))
                    gap = np.hypot(*(nodes[:count] - new).T)
                    near = np.nonzero(gap <= radius)[0]
                    near = near[world.segments_free(new, nodes[near])] if len(near) else near
                    if len(near):
                        candidate = near[np.argmin(cost[near] + gap[near])]
                        if cost[candidate] + gap[candidate] < cost[nearest] + np.hypot(*(nodes[nearest] - new)):
                            best = int(candidate)
                index = count
                nodes[index], parent[index] = new, best
                cost[index] = cost[best] + np.hypot(*(new - nodes[best]))
                children.append([])
                children[best].append(index)
                count += 1
                for other in near:
                    shorter = cost[index] + gap[other]
                    if shorter < cost[other] - 1e-9:
                        children[parent[other]].remove(other)
                        parent[other] = index
                        children[index].append(other)
                        _shift(cost, children, other, shorter - cost[other])
                if np.hypot(*(new - goal)) <= STEP and world.segments_free(new, goal)[0]:
                    finish.append(index)
        if finish:
            history[k] = np.min(cost[finish] + np.hypot(*(nodes[finish] - goal).T))
            if stop_at_first:
                history = history[:k + 1]
                break
    path = None
    if finish:
        index = finish[int(np.argmin(cost[finish] + np.hypot(*(nodes[finish] - goal).T)))]
        path = [goal]
        while index >= 0:
            path.append(nodes[index])
            index = parent[index]
        path = np.array(path[::-1])
    return Result(path, float(history[-1]), history, nodes[:count].copy(), parent[:count].copy())


def _shift(cost, children, root, change):
    stack = [root]
    while stack:
        node = stack.pop()
        cost[node] += change
        stack.extend(children[node])


def shortest_path(world: World, start, goal) -> float:
    """Exact shortest path for a point among boxes, through the box corners."""
    corners = world.boxes[:, [0, 1, 0, 3, 2, 1, 2, 3]].reshape(-1, 2)
    points = np.vstack([start[:2], goal[:2], corners[world.is_free(*corners.T)]])
    cost, done = np.full(len(points), np.inf), np.zeros(len(points), dtype=bool)
    cost[0] = 0.0
    while not done[1]:
        i = int(np.argmin(np.where(done, np.inf, cost)))
        done[i] = True
        reach = world.segments_free(points[i], points)
        cost = np.where(reach, np.minimum(cost, cost[i] + np.hypot(*(points - points[i]).T)), cost)
    return float(cost[1])
