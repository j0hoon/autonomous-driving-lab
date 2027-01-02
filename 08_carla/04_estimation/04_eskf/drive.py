"""Drive the CARLA car with an IMU at 100 Hz and a GNSS receiver in the same place, and keep the truth beside them."""
import pathlib
import sys

import carla
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "02_control" / "02_pure_pursuit")]

from adlab.path import Path
from adlab.simulation import CONTROL_DT
from bridge import Frame, Vehicle
from pure_pursuit import PurePursuit
from sensors import METRES_PER_DEGREE, Sensor, attached, calibrate
from town import STEP, Road, town_world, turned
from twin import Compensated, TwinParams

DT = 0.01  # The IMU answers once per step of the world.
MIRROR = np.diag([1.0, -1.0, 1.0])  # CARLA's y axis points to the right.
COLUMNS = {"p": 3, "R": 9, "v": 3, "accel": 3, "gyro": 3, "fix": 3}  # Right-handed; accel and gyro as the sensor gives them, mirrored.
DRIVES = {  # Start of the lane in CARLA's coordinates, turns at the junctions, and speed.
    "city": (Road("Town03_Opt", 132.0, -6.6, 720.0), (90.0,), 10.0),  # Its lane leads up the hill; left at the top, down again, then under the elevated railway.
    "highway": (Road("Town04_Opt", -335.0, 30.2, 660.0), (), 11.0),  # Straight, over a crest 11 m high.
}


def route(world, road, turns):
    """Lane middle that takes the given turns one after the other; otherwise it goes straight on."""
    points, left = [world.get_map().get_waypoint(carla.Location(road.x, road.y, 0.0))], list(turns)
    while len(points) * STEP <= road.length:
        ways = points[-1].next(STEP)
        if not ways:
            break
        if left and len(ways) > 1 and max(turned(p, left[0])[0] for p in ways) == 0:
            points.append(max(ways, key=lambda p: turned(p, left[0])))
            points += points[-1].next_until_lane_end(STEP)
            left.pop(0)
            continue
        yaw = points[-1].transform.rotation.yaw
        points.append(min(ways, key=lambda p: abs((p.transform.rotation.yaw - yaw + 180.0) % 360.0 - 180.0)))
    start = points[0].transform
    frame = Frame(start.location.x, -start.location.y, -np.deg2rad(start.rotation.yaw), start.location.z)
    xy = np.array([frame.find(p.transform.location.x, p.transform.location.y) for p in points])
    xy = xy[np.r_[True, np.hypot(*np.diff(xy, axis=0).T) > 0.1]]
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    curve, fine = CubicSpline(s, xy), np.arange(0.0, s[-1], 0.1)
    (x, y), (dx, dy) = curve(fine).T, curve(fine, 1).T
    yaw = np.unwrap(np.arctan2(dy, dx))
    return frame, Path(x, y, yaw, gaussian_filter1d(np.gradient(yaw, fine), 10.0), fine)


def speeds(path, cruise, side=2.5, pull=1.2):
    """Speed along the path: at most `side` m/s^2 sideways, and `pull` m/s^2 when slowing down or speeding up."""
    v = np.minimum(cruise, np.sqrt(side / np.maximum(np.abs(path.curvature), 1e-4)))
    for order in (range(1, len(v)), range(len(v) - 2, -1, -1)):
        step = 1 if order.step < 0 else -1
        for i in order:
            v[i] = min(v[i], np.sqrt(v[i + step] ** 2 + 2.0 * pull * 0.1))
    return v


def rotation(transform):
    """Body-to-world rotation with y to the left."""
    return MIRROR @ np.array(transform.get_matrix())[:3, :3] @ MIRROR


def xyz(vector):
    return MIRROR @ np.array([vector.x, vector.y, vector.z])


def load(port, town):
    """Load the town afresh: cars that an interrupted experiment left behind would stand in the way."""
    client = carla.Client("127.0.0.1", port)
    client.set_timeout(90.0)
    client.load_world(town)


def record(port, name, film=None):
    """Rows of COLUMNS every DT, without any sensor noise."""
    road, turns, cruise = DRIVES[name]
    rows = []
    load(port, road.town)
    with town_world(port, road.town, rendering=film is not None) as world:
        frame, path = route(world, road, turns)
        settings = world.get_settings()
        settings.fixed_delta_seconds = DT
        world.apply_settings(settings)
        wanted = speeds(path, cruise)
        car = Vehicle(world, frame=frame, at=(-32.0, 0.0))
        try:
            calibrate(car)
            centre = car.rear_offset  # Both sensors sit at CARLA's reference point of the car.
            with attached(Sensor(car, "other.imu", x=centre), Sensor(car, "other.gnss", x=centre)) as (imu, gnss):
                car.place(-30.0, 0.0)
                k = 0
                while True:
                    state = car.state()
                    i = path.nearest_index(state)
                    if path.s[i] > path.s[-1] - 15.0:
                        break
                    if k % round(CONTROL_DT / DT) == 0:
                        target = wanted[min(i + round(3.0 * state.v), len(wanted) - 1)] if state.x < 0.0 else wanted[i]
                        control = Compensated(PurePursuit(car.wheelbase, max(4.0, 0.6 * state.v)))
                        _, steer = control(state, path)
                        car.ask(float(np.clip(1.5 * (target - state.v), -2.5, 2.0)), steer)
                    inertial, fix = imu.read(), gnss.read()
                    pose, velocity = car.actor.get_transform(), car.actor.get_velocity()
                    gyro = inertial.gyroscope
                    rows.append(np.r_[xyz(pose.location), rotation(pose).ravel(), xyz(velocity), xyz(inertial.accelerometer), -gyro.x, gyro.y, -gyro.z,
                                      fix.longitude * METRES_PER_DEGREE * np.cos(np.deg2rad(car.latitude)) - car.longitude_metres,
                                      -(fix.latitude - car.latitude) * METRES_PER_DEGREE, fix.altitude])
                    if film:
                        film(world, [car], k)
                    car.advance()
                    k += 1
        finally:
            if film:
                film.close()
            car.actor.destroy()
    return np.array(rows)


def split(rows):
    """The columns by name."""
    parts = np.split(rows, np.cumsum(list(COLUMNS.values()))[:-1], axis=1)
    return dict(zip(COLUMNS, parts)) | {"R": parts[1].reshape(-1, 3, 3)}
