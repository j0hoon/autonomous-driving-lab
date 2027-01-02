"""Record what the CARLA car did, and ask a model to repeat it from the same wheel angles and speeds. Shared by the two model topics."""
import numpy as np

from adlab.simulation import CONTROL_DT
from pure_pursuit import PurePursuit
from twin import Compensated, Twin, TwinParams, closed_loop

CAR = TwinParams()
COLUMNS = ("x", "y", "yaw", "v", "rate", "wheel")


class Recorded:
    """A car that writes down its state before every control period."""

    def __init__(self, car):
        self.car, self.rows = car, []
        self.start, self.state, self.wheel_angle = car.start, car.state, car.wheel_angle

    def note(self):
        s = self.car.state()
        self.rows.append((s.x, s.y, s.yaw, s.v, self.car.yaw_rate(), self.car.wheel_angle()))

    def tick(self, accel, steer):
        self.note()
        self.car.tick(accel, steer)


def drive(car, path, v, lookahead=None, lost=3.0):
    """Follow the lane at speed v. Returns one row of COLUMNS per control period."""
    recorded = Recorded(car)
    controller = Compensated(PurePursuit(CAR.wheelbase, lookahead or max(5.0, 0.6 * v)))
    closed_loop(recorded, controller, path, 0.0, v, lost=lost)
    rows = np.array(recorded.rows)
    rows[:, 2] = np.unwrap(rows[:, 2])
    return rows


def sideways(rows):
    """Sideways speed of the rear axle at every row, from the positions."""
    step, yaw = np.diff(rows[:, :2], axis=0) / CONTROL_DT, (rows[1:, 2] + rows[:-1, 2]) / 2.0
    between = -np.sin(yaw) * step[:, 0] + np.cos(yaw) * step[:, 1]
    return np.concatenate([between[:1], (between[1:] + between[:-1]) / 2.0, between[-1:]])


def inputs(rows, first, steps):
    """Speed and wheel angle during each of the periods after row `first`. The wheels read at the end of a period were there all along."""
    part = rows[first:first + steps + 1]
    return (part[1:, 3] + part[:-1, 3]) / 2.0, part[1:, 5]


def kinematic(method, rows, first, steps, every=1, fine=1):
    """Pose after `steps` control periods, with one model step per `every` periods, or `fine` steps per period."""
    v, wheel = inputs(rows, first, steps)
    pose = rows[first, :3].copy()
    for k in range(0, steps, every):
        n = min(every, steps - k)
        speed, angle = v[k:k + n].mean(), np.arctan(np.tan(wheel[k:k + n]).mean())
        for _ in range(fine):
            pose = method(pose, speed, angle, CAR.wheelbase, n * CONTROL_DT / fine)
    return pose


def dynamic(rows, first, steps, slide=None, params=CAR):
    """The same with the measured tyre model. `slide` is sideways(rows)."""
    v, wheel = inputs(rows, first, steps)
    car = Twin(params)
    car.x, car.y, car.yaw, _, car.yaw_rate, car.wheel = rows[first]
    car.rear_vy = (sideways(rows) if slide is None else slide)[first]
    for speed, angle in zip(v, wheel):
        car.v, car.wheel = speed, angle
        car.tick(0.0, angle)
    return np.array([car.x, car.y, car.yaw])


# Pieces of constant curvature, from and to this distance along the road [m].
BENDS = {("DOWNTOWN", 1): (132.0, 161.0), ("HIGHWAY", 1): (20.0, 146.0), ("HIGHWAY", 2): (305.0, 520.0)}


def inside(rows, path, road, bend, before=0.0):
    """Rows within a bend that leave at least `before` metres to its end, and its mean curvature."""
    begin, end = BENDS[road, bend]
    s = path.s[[np.argmin(np.hypot(path.x - x, path.y - y)) for x, y in rows[:, :2]]]
    return np.flatnonzero((s >= begin) & (s <= end - before)), path.curvature[(path.s >= begin) & (path.s <= end)].mean()
