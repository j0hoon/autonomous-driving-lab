"""Teslas in CARLA on the three avenues of Town05: calm drivers who stop at the traffic lights, each car with CARLA's own GNSS receiver."""
import pathlib
import sys

import carla
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "06_prediction" / "02_idm_mobil")]

from adlab.simulation import CONTROL_DT
from bridge import Frame, Vehicle
from idm import Driver, idm
from longitudinal import FRONT, REAR
from sensors import attached, gnss, to_plane
from town import town_world

TOWN, DT = "Town05_Opt", 0.1
AVENUES = {"north": 90.0, "middle": 0.0, "south": -90.0}  # Right-handed y of the three streets that run east and west.
WEST, EAST = -240.0, 70.0  # All three are straight between these.
GREEN, YELLOW, RED = 16.0, 3.0, 13.0  # Seconds that the avenue sees each colour; the crossing street gets its turn during our red.
COMFORT = 3.5  # Nobody brakes harder than this [m/s^2].


def lanes(world):
    """Lane middles of the avenues as {(avenue, way, y): x positions along the way}."""
    found = {}
    for p in world.get_map().generate_waypoints(2.0):
        x, y, yaw = p.transform.location.x, -p.transform.location.y, -np.deg2rad(p.transform.rotation.yaw)
        name, way = min(AVENUES, key=lambda a: abs(AVENUES[a] - y)), 1 if np.cos(yaw) > 0.0 else -1
        if abs(AVENUES[name] - y) < 9.0 and abs(np.sin(yaw)) < 0.03 and not p.is_junction and WEST < x < EAST:
            found.setdefault((name, way, round(y)), []).append((way * x, y))
    return {key: np.array(sorted(rows)) for key, rows in found.items() if len(rows) > 40}


class Lights:
    """All traffic lights of the town on one clock; `stops` are the lines on the avenues."""

    def __init__(self, world, rng):
        self.stops, self.groups, known = [], [], set()
        for light in world.get_actors().filter("traffic.traffic_light"):
            if light.id in known:
                continue
            group, offset = list(light.get_group_traffic_lights()), rng.uniform(0.0, GREEN + YELLOW + RED)
            known |= {one.id for one in group}
            ours = []
            for one in group:
                one.freeze(True)
                lines = [p.transform for p in one.get_stop_waypoints()]
                mine = [(np.sign(np.cos(np.deg2rad(t.rotation.yaw))) * t.location.x, -t.location.y, np.sign(np.cos(np.deg2rad(t.rotation.yaw)))) for t in lines
                        if abs(np.sin(np.deg2rad(t.rotation.yaw))) < 0.1 and min(abs(-t.location.y - y) for y in AVENUES.values()) < 9.0]
                ours.append(bool(mine))
                self.stops += [(x, y, way, offset) for x, y, way in mine]
            self.groups.append((group, ours, offset))
        self.shown = {}

    @staticmethod
    def phase(t, offset):
        t = (t + offset) % (GREEN + YELLOW + RED)
        return ("Green", "Red") if t < GREEN else ("Yellow", "Red") if t < GREEN + YELLOW else ("Red", "Green" if 1.0 < t - GREEN - YELLOW < RED - 4.0 else "Red")

    def show(self, t):
        for number, (group, ours, offset) in enumerate(self.groups):
            colours = self.phase(t, offset)
            if self.shown.get(number) != colours:
                self.shown[number] = colours
                for one, mine in zip(group, ours):
                    one.set_state(getattr(carla.TrafficLightState, colours[0 if mine else 1]))

    def line_ahead(self, t, front, y, way, v):
        """Distance to the next line we have to stop at, or a large number."""
        gaps = [(x - front, offset) for x, at, towards, offset in self.stops if towards == way and abs(at - y) < 1.5 and x > front - 0.5]
        for gap, offset in sorted(gaps)[:1]:
            colour = self.phase(t, offset)[0]
            if colour == "Red" or (colour == "Yellow" and v**2 / (2.0 * max(gap, 0.1)) < COMFORT):
                return max(gap, 0.3)
        return 1e3


def park(world, cars, middle, wanted, way):
    """Add a car at the first free place of the lane from `wanted` on. Inside a junction the lane has no points."""
    for target in wanted + np.arange(0.0, 60.0, 3.0):
        x, y = middle[np.argmin(np.abs(middle[:, 0] - target))]
        try:
            cars.append(Vehicle(world, frame=Frame(way * x, y, 0.0 if way > 0 else np.pi)))
            return x, y
        except RuntimeError:  # Another car stands there.
            pass
    raise RuntimeError("no free place in this lane")


def load(port, town):
    """Load the town afresh: cars that an interrupted experiment left behind would stand in the way."""
    client = carla.Client("127.0.0.1", port)
    client.set_timeout(90.0)
    client.load_world(town)


def record(port, gps_std, seed, seconds=100.0, per_lane=2, film=None):
    """Drive and return {avenue_number: rows of position, speed and GNSS reading every DT, along the direction of travel}."""
    rng, rows, cars = np.random.default_rng(seed), {}, []
    load(port, TOWN)
    with town_world(port, TOWN, rendering=film is not None) as world:
        lights = Lights(world, rng)
        try:
            for (name, way, _), middle in lanes(world).items():
                x = middle[0, 0] + rng.uniform(2.0, 8.0)
                for _ in range(per_lane):
                    x, y = park(world, cars, middle, x, way)
                    driver = Driver(rng.uniform(10.5, 14.0), rng.uniform(1.0, 1.8), rng.uniform(1.0, 2.0), rng.uniform(1.5, 2.5))
                    rows[f"{name}_{len(rows)}"] = (way, x, y, driver, [])
                    x += rng.uniform(13.0, 25.0)
            with attached(*(gnss(car, gps_std, seed=100 * seed + i + 1) for i, car in enumerate(cars))) as receivers:
                for k in range(round(seconds / CONTROL_DT)):
                    t, states = k * CONTROL_DT, [car.state() for car in cars]
                    lights.show(t)
                    where = [(way, y, x + s.x) for (way, x, y, _, _), s in zip(rows.values(), states)]
                    for car, s, (way, y, at), (_, x, _, driver, log), receiver in zip(cars, states, where, rows.values(), receivers):
                        leads = [(other - REAR - at - FRONT, t2.v) for (w2, y2, other), t2 in zip(where, states) if w2 == way and abs(y2 - y) < 1.0 and other > at]
                        gap, v_lead = min(leads, default=(1e3, 0.0))
                        line = lights.line_ahead(t, at + FRONT, y, way, s.v) + driver.min_gap - 1.0  # Stop one metre before the line.
                        ask = min(idm(s.v, max(gap, 0.3), v_lead, driver), idm(s.v, max(line, 0.3), 0.0, driver))
                        if s.v < 0.1 and ask < 0.05:
                            car.command(-1.0, 0.0)
                        else:
                            car.ask(max(ask, -COMFORT), float(np.clip(-0.02 * s.y - 0.3 * s.yaw, -0.05, 0.05)))
                        if k:
                            fix = receiver.read()
                            if k % 2 == 0:
                                log.append((s.x, s.v, to_plane(fix, car)[0], at))  # The receiver sits above the rear axle.
                    if film:
                        film(world, cars, k)
                    cars[0].advance(*cars[1:])
        finally:
            if film:
                film.close()
            for car in cars:
                car.actor.destroy()
            world.tick()
    return {name: cut(way, np.array(log)) for name, (way, _, _, _, log) in rows.items()}


def cut(way, log):
    """Steps before the car leaves the straight part of its avenue."""
    gone = log[:, 3] > (EAST if way > 0 else -WEST)
    return log[: np.argmax(gone) if gone.any() else len(log), :3]
