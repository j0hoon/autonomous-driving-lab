"""A* on the lanes of a town: the nodes are points of CARLA's OpenDRIVE map, the edges are what traffic may do there."""
import heapq
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

from adlab.path import Path

SPACING, CHANGE = 5.0, 30.0  # Distance between the nodes of a lane, and the road a lane change takes [m].


@dataclass(frozen=True)
class Graph:
    nodes: np.ndarray  # (n, 2), right-handed.
    edges: np.ndarray  # (m, 2) from, to.

    def links(self, both_ways=False):
        """Neighbours and lengths of every node. `both_ways` forgets the direction of traffic."""
        edges = np.vstack([self.edges, self.edges[:, ::-1]]) if both_ways else self.edges
        length = np.hypot(*(self.nodes[edges[:, 1]] - self.nodes[edges[:, 0]]).T)
        out = [[] for _ in self.nodes]
        for (a, b), one in zip(edges.tolist(), length.tolist()):
            out[a].append((b, one))
        return out


@dataclass(frozen=True)
class Result:
    path: list
    cost: float
    expanded: list


def read(town_map):
    """Lane points every SPACING metres, linked to what lies ahead and to the lane beside it where the markings allow a change."""
    import carla
    points = [p for p in town_map.generate_waypoints(SPACING) if p.lane_type == carla.LaneType.Driving]
    lanes = {}
    for i, p in enumerate(points):
        lanes.setdefault((p.road_id, p.section_id, p.lane_id), []).append((p.s, i))

    def nearest(p):
        found = lanes.get((p.road_id, p.section_id, p.lane_id))
        return min(found, key=lambda one: abs(one[0] - p.s))[1] if found else None

    edges = set()
    for i, p in enumerate(points):
        ahead = {nearest(q) for q in p.next(SPACING)} - {None, i} or {nearest(q) for q in p.next(1.6 * SPACING)} - {None, i}
        edges |= {(i, j) for j in ahead}
        for side, allowed in ((p.get_left_lane(), carla.LaneChange.Left), (p.get_right_lane(), carla.LaneChange.Right)):
            if p.is_junction or side is None or not int(p.lane_change) & int(allowed) or side.lane_id * p.lane_id < 0 or side.lane_type != carla.LaneType.Driving:
                continue
            edges |= {(i, nearest(q)) for q in side.next(CHANGE) if q.road_id == p.road_id and nearest(q) is not None}
    places = np.array([(p.transform.location.x, -p.transform.location.y) for p in points])
    return Graph(places, np.array(sorted(edges)))


def search(graph, links, start, goal, weight=1.0):
    """Equation (1) of topic 03-01 with the straight line as h. weight 0 is Dijkstra."""
    guess = weight * np.hypot(*(graph.nodes - graph.nodes[goal]).T)
    cost, parent, closed, order, queue = {start: 0.0}, {start: None}, set(), [], [(guess[start], start)]
    while queue:
        _, node = heapq.heappop(queue)
        if node in closed:
            continue
        closed.add(node)
        order.append(node)
        if node == goal:
            path = [goal]
            while parent[path[-1]] is not None:
                path.append(parent[path[-1]])
            return Result(path[::-1], cost[goal], order)
        for other, length in links[node]:
            if cost[node] + length < cost.get(other, np.inf) - 1e-9:
                cost[other], parent[other] = cost[node] + length, node
                heapq.heappush(queue, (cost[other] + guess[other], other))
    return None


def smooth(points):
    """A drivable Path through the nodes of a route, starting at (0, 0) along x is left to the caller."""
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))])
    fine = np.arange(0.0, s[-1], 0.1)
    x, y = gaussian_filter1d(CubicSpline(s, points)(fine), 15.0, axis=0, mode="nearest").T
    path = Path.from_xy(x, y)
    return Path(path.x, path.y, path.yaw, gaussian_filter1d(path.curvature, 10.0), path.s)
