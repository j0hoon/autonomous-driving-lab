"""Drive the CARLA car along a lane and keep the poles that its laser finds."""
import pathlib
import sys
from contextlib import contextmanager

import carla
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "02_control" / "04_lqr")]

import poles
import town
from bridge import Vehicle
from lqr import LQR
from sensors import Sensor, attached
from twin import Compensated, TwinParams

SPEED, EVERY, MOST = 5.0, 2, 60  # Speed [m/s], control steps between two scans, and the most poles kept of one scan.
LASER_NOISE = 0.02  # Standard deviation of one laser distance [m], a common value in data sheets.


def load(port, town):
    """Load the town afresh: cars that an interrupted experiment left behind would stand in the way."""
    client = carla.Client("127.0.0.1", port)
    client.set_timeout(90.0)
    client.load_world(town)


@contextmanager
def crowd(world, path, frame, count, seed):
    """Pedestrians who walk on the pavements within 25 m of the lane."""
    rng, walkers, guides = np.random.default_rng(seed), [], []
    world.set_pedestrians_seed(seed)
    world.set_pedestrians_cross_factor(0.0)
    library = world.get_blueprint_library()
    bodies, guide = library.filter("walker.pedestrian.*"), library.find("controller.ai.walker")
    try:
        for _ in range(4000 if count else 0):
            place = world.get_random_location_from_navigation()
            if place is None or np.hypot(*(np.array([path.x, path.y]).T - frame.find(place.x, place.y)).T).min() > 25.0:
                continue
            body = world.try_spawn_actor(bodies[int(rng.integers(len(bodies)))], carla.Transform(place + carla.Location(z=0.8)))
            if body:
                walkers.append(body)
            if len(walkers) == count:
                break
        world.tick()
        guides += [world.spawn_actor(guide, carla.Transform(), body) for body in walkers]
        world.tick()
        for one in guides:
            one.start()
            one.go_to_location(world.get_random_location_from_navigation())
            one.set_max_speed(1.3)
        yield walkers
    finally:
        for one in guides:
            one.stop()
            one.destroy()
        for body in walkers:
            body.destroy()
        world.tick()


def record(world, road, seed, walkers=30, film=None):
    """Drive one road. Returns per scan the pose on the map, the speed, the wheel angle, and the poles seen from the rear axle (NaN where none)."""
    frame, path = town.lane(world, road)
    car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
    control = Compensated(LQR(TwinParams().as_vehicle_params(SPEED), SPEED, q_lateral=10.0, r=100.0))  # As tuned in topic 08-02-06.
    rows, seen = [], []
    try:
        with crowd(world, path, frame, walkers, seed), attached(Sensor(car, "lidar.ray_cast", z=poles.MOUNT, **poles.beams(noise=LASER_NOISE, seed=seed + 1))) as (laser,):
            car.start(0.0, SPEED)
            for k in range(10**6):
                state = car.state()
                if path.s[path.nearest_index(state)] > path.s[-1] - 12.0:
                    break
                scan = laser.read()
                if film:
                    film(world, [car], k)
                if k % EVERY == 0:
                    found = poles.detect(poles.points_of(scan))
                    found = found[np.argsort(np.hypot(*found.T))][:MOST]
                    rows.append((*frame.find_back(state.x, state.y), state.yaw + frame.yaw, state.v, car.wheel_angle()))
                    seen.append(np.vstack([found, np.full((MOST - len(found), 2), np.nan)]))
                accel, steer = control(state, path)
                car.tick(accel + 2.0 * (SPEED - state.v), steer)
    finally:
        if film:
            film.close()
        car.actor.destroy()
    return np.array(rows), np.array(seen)


def spots(world, spacing=9.0):
    """Places from which the survey looks around: lane points, thinned out."""
    kept = []
    for p in world.get_map().generate_waypoints(6.0):
        spot = np.array([p.transform.location.x, -p.transform.location.y, p.transform.location.z])
        if all(np.hypot(*(spot - other)[:2]) > spacing for other in kept):
            kept.append(spot)
    return kept
