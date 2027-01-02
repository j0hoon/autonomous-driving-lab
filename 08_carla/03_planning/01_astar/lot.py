"""The parking lot of CARLA's Town04 as a World of this repository. Topics 03-01 to 03-03 share it.

Every fence panel and every parked car stands along the axes, so the boxes of the original planners fit as they are.
"""
import pathlib
import sys
from contextlib import contextmanager
from dataclasses import dataclass

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).parents[2]))

from adlab.world import World

FILE = pathlib.Path(__file__).parent / "results" / "lot.npz"
TOWN = "Town04_Opt"
ORIGIN, SIZE = np.array([263.6, 177.35]), np.array([42.5, 64.1])  # Inside of the fence, right-handed map coordinates.
GROUND = 0.1
ROWS = {"A": 272.5, "B": 280.0, "C": 290.5, "D": 298.5}  # Middle of the slots.
SLOTS = np.array([188.1, 191.5, 194.7, 197.9, 201.0, 204.2, 207.5, 210.8, 214.0, 217.1, 220.2, 223.4, 226.5, 229.6, 232.9, 235.9])
OPEN = {("A", 10), ("A", 11), ("B", 10), ("B", 11), ("C", 4), ("C", 5), ("D", 4), ("D", 5)}  # Two ways through the rows.
TARGET = ("C", 12)  # The slot to park in.
MODELS = ("audi.a2", "audi.tt", "bmw.grandtourer", "chevrolet.impala", "citroen.c3", "dodge.charger_2020", "ford.mustang", "jeep.wrangler_rubicon",
          "lincoln.mkz_2020", "mercedes.coupe", "mini.cooper_s", "nissan.micra", "nissan.patrol", "seat.leon", "toyota.prius")

# Model 3 from the rear axle: bumpers and half the width with mirrors, covered by five discs.
FRONT, REAR, HALF_WIDTH = 3.811, 0.981, 1.082
DISCS = 5
HALF_PIECE = (FRONT + REAR) / (2 * DISCS)
DISC_OFFSETS = -REAR + HALF_PIECE * (2 * np.arange(DISCS) + 1)
DISC_RADIUS = float(np.hypot(HALF_PIECE, HALF_WIDTH))
OUTLINE = np.array([(x, side * HALF_WIDTH) for side in (-1, 1) for x in np.linspace(-REAR, FRONT, 49)]
                   + [(x, y) for x in (-REAR, FRONT) for y in np.linspace(-HALF_WIDTH, HALF_WIDTH, 23)])

START, GOAL = (3.0, 32.0, np.pi / 2), (40.0, 32.0, np.pi / 2)  # West and east aisle.


@dataclass(frozen=True)
class Lot(World):
    """World whose car is the Model 3."""

    def distance(self, x, y):
        """Same as World.distance, but all boxes at once: with this many cars the loop over them is slow."""
        x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
        if x.size > 4096:
            return World.distance(self, x, y)
        xmin, ymin, xmax, ymax = self.bounds
        edge = np.minimum(np.minimum(x - xmin, xmax - x), np.minimum(y - ymin, ymax - y))
        x0, y0, x1, y1 = self.boxes.T
        dx, dy = np.maximum(x0 - x[..., None], x[..., None] - x1), np.maximum(y0 - y[..., None], y[..., None] - y1)
        gap = np.hypot(np.maximum(dx, 0.0), np.maximum(dy, 0.0)) + np.minimum(np.maximum(dx, dy), 0.0)
        return np.minimum(edge, gap.min(axis=-1))

    def car_clearance(self, x, y, yaw):
        """Distance from the five discs to the nearest obstacle."""
        x, y, yaw = (np.asarray(v, dtype=float)[..., None] for v in (x, y, yaw))
        return self.distance(x + DISC_OFFSETS * np.cos(yaw), y + DISC_OFFSETS * np.sin(yaw)).min(axis=-1) - DISC_RADIUS

    def body_clearance(self, x, y, yaw, half_width=HALF_WIDTH):
        """Distance from the outline of the car itself, which the discs exceed a little."""
        x, y, yaw = (np.asarray(v, dtype=float)[..., None] for v in (x, y, yaw))
        a, b = OUTLINE.T * ((1.0,), (half_width / HALF_WIDTH,))
        return self.distance(x + a * np.cos(yaw) - b * np.sin(yaw), y + a * np.sin(yaw) + b * np.cos(yaw)).min(axis=-1)

    def inflated(self, margin):
        return Lot(*vars(World.inflated(self, margin)).values())


def load():
    with np.load(FILE) as data:
        return Lot(np.array([0.0, 0.0, *SIZE]), data["boxes"])


def slot_middle(row, k):
    return np.array([ROWS[row], SLOTS[k]]) - ORIGIN


def frame():
    from bridge import Frame
    return Frame(*ORIGIN, 0.0, GROUND)


def native_boxes(world):
    """Cars that belong to the map, and the posts of its lamps, as (xmin, ymin, xmax, ymax) in the lot."""
    import carla
    cars, posts = [], []
    for kind, found in ((carla.CityObjectLabel.Car, cars), (carla.CityObjectLabel.Poles, posts)):
        for thing in world.get_environment_objects(kind):
            box = thing.bounding_box
            middle = np.array([box.location.x, -box.location.y]) - ORIGIN
            if (middle > 0).all() and (middle < SIZE).all() and (found is cars or "doble" in thing.name and box.extent.z > 1.0):
                half = np.array([box.extent.x, box.extent.y]) if found is cars else np.array([0.25, 0.25])  # The arms of a lamp hang 8 m high.
                found.append([*(middle - half), *(middle + half)])
    return np.array(cars), np.array(posts)


@contextmanager
def parked(world, seed=0):
    """Fill the free slots with CARLA's cars. Yields the boxes of everything that stands in the lot."""
    import carla
    rng = np.random.default_rng(seed)
    cars, posts = native_boxes(world)
    middles = (cars[:, :2] + cars[:, 2:]) / 2.0
    actors, boxes = [], []
    try:
        for row in ROWS:
            for k in range(len(SLOTS)):
                x, y = slot_middle(row, k)
                name, turn, shift, empty = rng.choice(MODELS), rng.integers(2), rng.uniform(-0.15, 0.15, 2), rng.random() < 0.1
                taken = np.hypot(*(middles - (x, y)).T).min() < 1.5
                if taken or empty or (row, k) in OPEN or (row, k) == TARGET:
                    continue
                blueprint = world.get_blueprint_library().find(f"vehicle.{name}")
                place = carla.Transform(carla.Location(x + shift[0] + ORIGIN[0], -(y + shift[1] + ORIGIN[1]), GROUND + 0.3), carla.Rotation(yaw=180.0 * turn))
                actor = world.spawn_actor(blueprint, place)
                actors.append(actor)
                box = actor.bounding_box
                middle = np.array([x, y]) + shift + (1 - 2 * turn) * np.array([box.location.x, -box.location.y])
                half = np.array([box.extent.x, box.extent.y])
                boxes.append([*(middle - half), *(middle + half)])
        for _ in range(40):
            world.tick()
        for actor in actors:  # Settled on their wheels; from now on they stay.
            actor.set_simulate_physics(False)
        world.tick()
        yield np.vstack([cars, boxes, posts])
    finally:
        for actor in actors:
            actor.destroy()
        world.tick()
