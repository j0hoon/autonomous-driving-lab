import numpy as np

from adlab.path import Path


def nearest_sample(path: Path, x: float, y: float) -> tuple[float, float]:
    i = int(np.argmin(np.hypot(path.x - x, path.y - y)))
    d = -np.sin(path.yaw[i]) * (x - path.x[i]) + np.cos(path.yaw[i]) * (y - path.y[i])
    return float(path.s[i]), float(d)


def chord_projection(path: Path, x: float, y: float) -> tuple[float, float]:
    """Project onto the straight segments between path samples and keep the closest one."""
    ax, ay = path.x[:-1], path.y[:-1]
    bx, by = np.diff(path.x), np.diff(path.y)
    ratio = np.clip(((x - ax) * bx + (y - ay) * by) / (bx**2 + by**2), 0.0, 1.0)
    distance = np.hypot(ax + ratio * bx - x, ay + ratio * by - y)
    i = int(np.argmin(distance))
    side = np.sign(bx[i] * (y - ay[i]) - by[i] * (x - ax[i]))
    return float(path.s[i] + ratio[i] * (path.s[i + 1] - path.s[i])), float(side * distance[i])


def newton_projection(path: Path, x: float, y: float, iterations=5) -> tuple[float, float]:
    """Solve (p - r(s)) . t(s) = 0, starting from the nearest sample."""
    s, d = nearest_sample(path, x, y)
    for _ in range(iterations):
        rx, ry, yaw = to_reference(path, s)
        along = np.cos(yaw) * (x - rx) + np.sin(yaw) * (y - ry)
        d = -np.sin(yaw) * (x - rx) + np.cos(yaw) * (y - ry)
        s += along / (1.0 - np.interp(s, path.s, path.curvature) * d)
    return float(s), float(d)


def to_reference(path: Path, s: float) -> tuple[float, float, float]:
    return np.interp(s, path.s, path.x), np.interp(s, path.s, path.y), np.interp(s, path.s, path.yaw)


def to_cartesian(path: Path, s: float, d: float) -> tuple[float, float]:
    x, y, yaw = to_reference(path, s)
    return float(x - d * np.sin(yaw)), float(y + d * np.cos(yaw))
