"""Where a steering law starts to swing: on paper, on the model and on the CARLA car. Shared by the three steering topics."""
import numpy as np
from scipy.linalg import expm

from adlab.simulation import CONTROL_DT, Log
from twin import GRAVITY, TwinParams, Twin, closed_loop

CAR = TwinParams()
OFFSET, LOST = 0.2, 1.7  # Starting error and the error at which a drive counts as lost [m]; the wheels are then on the lane line.


def error_model(v, slip=True, car=CAR):
    """(A, B) of [e, heading error, sideways speed of the rear axle, yaw rate] for small angles. Without slip only the yaw rate lags."""
    c, length, rear, rho = car.grip_slope * GRAVITY, car.wheelbase, car.rear, car.inertia_ratio
    turn = c / (length * rho)
    a = np.array([[0.0, v, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0],
                  [0.0, 0.0, -c / v, -c * rear / v - v + rear * turn * length / v], [0.0, 0.0, 0.0, -turn * length / v]])
    b = np.array([[0.0], [0.0], [c * rear / length - rear * turn], [turn]])
    if not slip:
        a[:, 2] = a[2, :] = b[2, :] = 0.0
        a[2, 2] = -1.0  # Unused now; it must not count as a motion that never dies out.
    return a, b


def radius(gain, v, slip=True, car=CAR, period=CONTROL_DT):
    """Largest eigenvalue magnitude over one control period for steer = -gain @ [e, heading error]."""
    a, b = error_model(v, slip, car)
    both = expm(np.block([[a, b], [np.zeros((1, 5))]]) * period)
    return float(np.abs(np.linalg.eigvals(both[:4, :4] - both[:4, 4:] @ np.array([[*gain, 0.0, 0.0]]))).max())


def length_of(v):
    """Road for a test at speed v: as long as in chapter 02, or as the free highway allows."""
    return min(40.0 + 15.0 * v, 360.0)


def decays(log):
    """Chapter 02's test: the last quarter swings less than half as far as the first."""
    size, n = np.abs(log.lateral_error), len(log.t) // 4
    return bool(size.max() < LOST and size[-n:].max() < 0.5 * size[:n].max())


def test(car, controller, path, v, y0=OFFSET):
    return closed_loop(car, controller, path, y0, v, lost=LOST)


def calm(log):
    """For gains that are too high: the front wheels must come to rest as well, since fast chatter hardly moves the car."""
    size, n = np.abs(log.steer), len(log.t) // 4
    return decays(log) and bool(size[-n:].max() < 0.5 * size[:n].max())


def bend(path, log, shortest=300):
    """Mean curvature, and mean lateral error, in the last quarter of the first long bend."""
    strong = np.flatnonzero(np.abs(path.curvature) > 0.7 * np.abs(path.curvature).max())
    first = next(r for r in np.split(strong, np.flatnonzero(np.diff(strong) > 1) + 1) if len(r) > shortest)
    last = first[-len(first) // 4:]
    at = np.array([np.argmin(np.hypot(path.x - x, path.y - y)) for x, y in zip(log.x, log.y)])
    return path.curvature[last].mean(), log.lateral_error[(at >= last[0]) & (at <= last[-1])].mean()


def pack(log):
    return np.array([getattr(log, name) for name in Log.__dataclass_fields__], dtype=np.float32)


def unpack(array):
    return Log(*array.astype(float))


def soften(car, share):
    """Scale the side stiffness of all four CARLA tyres."""
    physics = car.actor.get_physics_control()
    wheels = physics.wheels
    for wheel in wheels:
        wheel.lat_stiff_value *= share
    physics.wheels = wheels
    car.actor.apply_physics_control(physics)
    for _ in range(40):
        car.advance()


def rms(values):
    return float(np.sqrt(np.mean(values**2)))


def load(folder, parts):
    """All records of the measured parts in one dictionary."""
    data = {}
    for part in parts:
        with np.load(folder / f"data_{part}.npz") as one:
            data.update({k: one[k] for k in one.files})
    return data


class Slow:
    """A controller that decides only every second period and holds its command in between."""

    def __init__(self, controller):
        self.controller, self.count = controller, 0

    def __call__(self, state, path):
        if self.count % 2 == 0:
            self.held = self.controller(state, path)
        self.count += 1
        return self.held
