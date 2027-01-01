from dataclasses import dataclass

import numpy as np

from adlab.vehicle import State, wrap_angle


@dataclass(frozen=True)
class Path:
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray
    curvature: np.ndarray
    s: np.ndarray

    @classmethod
    def from_xy(cls, x, y, spacing=0.1):
        s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
        s_new = np.arange(0.0, s[-1], spacing)
        x, y = np.interp(s_new, s, x), np.interp(s_new, s, y)
        yaw = np.unwrap(np.arctan2(np.gradient(y, s_new), np.gradient(x, s_new)))
        return cls(x, y, yaw, np.gradient(yaw, s_new), s_new)

    def nearest_index(self, state: State) -> int:
        return int(np.argmin(np.hypot(self.x - state.x, self.y - state.y)))

    def errors(self, state: State) -> tuple[float, float]:
        """Return lateral error (left of path is positive) and heading error."""
        i = self.nearest_index(state)
        dx, dy = state.x - self.x[i], state.y - self.y[i]
        lateral = -np.sin(self.yaw[i]) * dx + np.cos(self.yaw[i]) * dy
        return float(lateral), float(wrap_angle(state.yaw - self.yaw[i]))


def straight(length=200.0) -> Path:
    x = np.linspace(0.0, length, 2001)
    return Path.from_xy(x, np.zeros_like(x))


def lane_change(length=160.0, width=3.5, start=40.0, distance=40.0) -> Path:
    x = np.linspace(0.0, length, 4001)
    t = np.clip((x - start) / distance, 0.0, 1.0)
    return Path.from_xy(x, width * (10 * t**3 - 15 * t**4 + 6 * t**5))


def s_curve(length=200.0, amplitude=6.0, period=100.0) -> Path:
    x = np.linspace(0.0, length, 4001)
    return Path.from_xy(x, amplitude * (1.0 - np.cos(2.0 * np.pi * x / period)) / 2.0)


def arc(radius=50.0, lead=40.0, length=150.0) -> Path:
    """Straight lead-in followed by a left turn of constant radius."""
    angle = np.linspace(0.0, length / radius, 3001)
    x = np.concatenate([np.linspace(0.0, lead, 800, endpoint=False), lead + radius * np.sin(angle)])
    return Path.from_xy(x, np.concatenate([np.zeros(800), radius * (1.0 - np.cos(angle))]))
