"""Poles of a CARLA town (lamps, traffic lights, signs): a map of them, and a detector that finds them in one laser scan."""
import queue

import carla
import numpy as np
from scipy.ndimage import label

from adlab.simulation import CONTROL_DT

MOUNT, REACH = 2.0, 40.0  # Height of the laser above the road and its range [m].
LOW, HIGH = 0.6, 2.6  # Slice of height in which we look for poles [m].
CELL, WIDEST, SHORTEST = 0.15, 0.55, 0.9  # Grid cell, widest pole and shortest visible piece of one [m].
POLE_TAGS = (6, 7, 8)  # CARLA's labels for poles, traffic lights and signs; only the survey may read them.


def beams(semantic=False, noise=0.0, seed=0):
    """Settings of a 64-beam laser that turns once per control period. Only the plain one can be noisy."""
    options = dict(channels=64, range=REACH, rotation_frequency=1.0 / CONTROL_DT, points_per_second=round(64 * 1800 / CONTROL_DT), upper_fov=8.0, lower_fov=-12.0)
    if semantic:
        return options
    return options | dict(noise_stddev=noise, noise_seed=seed, dropoff_general_rate=0.0, dropoff_intensity_limit=0.0, atmosphere_attenuation_rate=0.0)


def points_of(scan):
    """Right-handed points in the sensor's frame, with height above the road."""
    xyz = np.frombuffer(scan.raw_data, np.float32).reshape(-1, 4)[:, :3].astype(float)
    return xyz * [1.0, -1.0, 1.0] + [0.0, 0.0, MOUNT]


def clusters(points):
    """Thin upright things in a cloud: rows of centre x, y, width and number of points."""
    points = points[(points[:, 2] > LOW) & (points[:, 2] < HIGH)]
    if len(points) == 0:
        return np.empty((0, 4))
    cell = np.floor(points[:, :2] / CELL).astype(int)
    cell -= cell.min(axis=0) - 1
    grid = np.zeros(cell.max(axis=0) + 2, bool)
    grid[tuple(cell.T)] = True
    names, count = label(grid, np.ones((3, 3)))
    owner = names[tuple(cell.T)]
    order = np.argsort(owner, kind="stable")
    rows = []
    for group in np.split(points[order], np.flatnonzero(np.diff(owner[order])) + 1):
        size = np.ptp(group, axis=0)
        if len(group) >= 5 and np.hypot(*size[:2]) < WIDEST and size[2] > SHORTEST:
            rows.append((*(group[:, :2].min(axis=0) + group[:, :2].max(axis=0)) / 2.0, np.hypot(*size[:2]), len(group)))
    return np.array(rows).reshape(-1, 4)


def detect(points, radius=0.05):
    """Poles in one scan, in the sensor's frame. We only see the near side, so the centre lies a radius behind it."""
    found = clusters(points)[:, :2]
    distance = np.hypot(*found.T)
    return found * (1.0 + radius / np.maximum(distance, 1.0))[:, None]


def survey(world, spots):
    """Map of all poles near the spots (right-handed x, y and height), from labelled scans at known places."""
    incoming, cloud = queue.Queue(), []
    blueprint = world.get_blueprint_library().find("sensor.lidar.ray_cast_semantic")
    for key, value in beams(semantic=True).items():
        blueprint.set_attribute(key, str(value))
    sensor = world.spawn_actor(blueprint, carla.Transform(carla.Location(0.0, 0.0, 50.0)))
    sensor.listen(incoming.put)
    try:
        for x, y, z in spots:
            sensor.set_transform(carla.Transform(carla.Location(float(x), float(-y), float(z + MOUNT))))
            frame = world.tick()
            while (scan := incoming.get(timeout=20.0)).frame < frame:
                pass
            rows = np.frombuffer(scan.raw_data, np.dtype([("xyz", np.float32, 3), ("cos", np.float32), ("id", np.uint32), ("tag", np.uint32)]))
            xyz = rows["xyz"][np.isin(rows["tag"], POLE_TAGS)] * [1.0, -1.0, 1.0] + [0.0, 0.0, MOUNT]
            place = scan.transform
            turn = -np.deg2rad(place.rotation.yaw)
            c, s = np.cos(turn), np.sin(turn)
            cloud.append(xyz @ np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]) + [place.location.x, -place.location.y, 0.0])
    finally:
        sensor.stop()
        sensor.destroy()
    return clusters(np.vstack(cloud))[:, :3]
