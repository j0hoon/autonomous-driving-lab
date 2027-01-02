"""The CARLA side of the loop: our car obeys the physics, the others are moved along their routes."""
from contextlib import contextmanager

import carla
import numpy as np

import town
from adlab.simulation import CONTROL_DT
from bridge import Vehicle
from loop import CENTRE, LASER, PEDESTRIAN, ROADS, stack
from sensors import Sensor, attached, gnss, imu, to_plane

POINT = [("x", "f4"), ("y", "f4"), ("z", "f4"), ("cos", "f4"), ("object", "u4"), ("tag", "u4")]


class CarlaBody:
    def __init__(self, car, world):
        self.car, self.world, self.puppets = car, world, []
        library = world.get_blueprint_library()
        for kind, height in (("walker.pedestrian.0015", 1.0), ("vehicle.tesla.model3", 0.5)):
            actor = world.spawn_actor(library.find(kind), car.frame.place(20.0 + 20.0 * len(self.puppets), 0.0, z=height))
            for _ in range(40):
                world.tick()
            self.puppets.append((actor, actor.get_location().z))
            actor.set_simulate_physics(False)

    def begin(self, road, actors):
        self.actors = actors
        for actor, z in self.puppets:  # Out of the way while our car comes back.
            actor.set_location(carla.Location(0.0, 500.0, z))
        self.car.start(0.0, stack.CRUISE)
        self.show()
        self.car.ask(0.0, 0.0)
        self.car.advance()
        self.wheel = None

    def show(self):
        """Put the others where the scenario wants them in the next step."""
        for (puppet, z), actor in zip(self.puppets, self.actors):
            x, y, yaw = actor.pose()
            shift = 0.0 if actor.half_size == PEDESTRIAN else CENTRE - self.car.rear_offset  # CARLA's origin is not the middle of the body.
            x, y = x - shift * np.cos(yaw), y - shift * np.sin(yaw)
            puppet.set_transform(self.car.frame.place(x, y, yaw, z - self.car.frame.z))

    def state(self):
        return self.car.state()

    def wheel_angle(self):
        if self.wheel is None:  # Asking CARLA takes milliseconds, so once per step is enough.
            self.wheel = self.car.wheel_angle()
        return self.wheel

    def gyro(self):
        return -self.inertial.read().gyroscope.z

    def gps(self):
        return to_plane(self.fix.read(), self.car)

    def look(self):
        hits = np.frombuffer(self.laser.read().raw_data, dtype=POINT)
        seen = []
        for puppet, _ in self.puppets:
            mine = hits[hits["object"] == puppet.id]
            seen.append(np.column_stack([mine["x"], -mine["y"]]).astype(float))
        return seen

    def move(self, accel, steer):
        self.show()
        if accel <= 0.0 and self.car.state().v < 0.1:
            self.car.command(-1.0, steer)
        else:
            self.car.ask(accel, steer)
        self.car.advance()
        self.wheel = None


@contextmanager
def carla_body(port, rendering=False):
    """Our car on the downtown road of Town10HD, with its sensors. Also writes down the roads for the model."""
    with town.town_world(port, town.DOWNTOWN.town, rendering) as world:
        frame, road = town.lane(world, town.DOWNTOWN)
        route = town.in_frame(frame, *town.lane(world, town.SIDE_STREET))
        first = int(np.searchsorted(route.s, 35.0))  # 16 m before the junction.
        if not ROADS.exists():  # Other processes may be reading it.
            ROADS.parent.mkdir(exist_ok=True)
            np.savez_compressed(ROADS, road=[road.x, road.y, road.yaw, road.curvature, road.s],
                                route=[route.x[first:], route.y[first:], route.yaw[first:], route.curvature[first:], route.s[first:] - route.s[first]])
        body = CarlaBody(Vehicle(world, frame=frame, at=(-30.0, 0.0)), world)
        laser = Sensor(body.car, "lidar.ray_cast_semantic", x=LASER, z=1.9, channels=64, range=70, rotation_frequency=round(1 / CONTROL_DT),
                       points_per_second=1_300_000, upper_fov=3, lower_fov=-20)
        try:
            with attached(gnss(body.car), imu(body.car), laser) as (body.fix, body.inertial, body.laser):
                yield body
        finally:
            for actor in [body.car.actor] + [puppet for puppet, _ in body.puppets]:
                actor.destroy()
