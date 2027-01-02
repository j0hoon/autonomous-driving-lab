"""Drive a CARLA vehicle through the State and VehicleParams used by the rest of this repository."""
from contextlib import contextmanager
from dataclasses import dataclass

import carla
import numpy as np

from adlab.simulation import CONTROL_DT
from adlab.vehicle import State, wrap_angle
from twin import PEDAL_MAP, PedalMap, TwinParams

MAX_STEER = TwinParams.max_steer
PLANE_LENGTH, PLANE_HALF_WIDTH = 700.0, 60.0
PLANE = f"""<?xml version="1.0" standalone="yes"?><OpenDRIVE>
<header revMajor="1" revMinor="4" name="plane" version="1" north="100" south="-100" east="{PLANE_LENGTH}" west="0"/>
<road name="plane" length="{PLANE_LENGTH}" id="1" junction="-1"><type s="0" type="town"/>
<planView><geometry s="0" x="0" y="0" hdg="0" length="{PLANE_LENGTH}"><line/></geometry></planView>
<elevationProfile><elevation s="0" a="0" b="0" c="0" d="0"/></elevationProfile><lateralProfile/>
<lanes><laneSection s="0">
<left><lane id="1" type="driving" level="false"><width sOffset="0" a="{PLANE_HALF_WIDTH}" b="0" c="0" d="0"/></lane></left>
<center><lane id="0" type="none" level="false"/></center>
<right><lane id="-1" type="driving" level="false"><width sOffset="0" a="{PLANE_HALF_WIDTH}" b="0" c="0" d="0"/></lane></right>
</laneSection></lanes></road></OpenDRIVE>"""


@dataclass(frozen=True)
class Frame:
    """Where the x axis of an experiment lies on a CARLA map. All values are right-handed: y = -CARLA's y, yaw = -CARLA's yaw."""
    x: float = 100.0
    y: float = 0.0
    yaw: float = 0.0
    z: float = 0.0  # Height of the road.

    def place(self, x, y, yaw=0.0, z=0.0):
        """CARLA transform of a pose in this frame."""
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return carla.Transform(carla.Location(float(self.x + c * x - s * y), float(-(self.y + s * x + c * y)), float(self.z + z)),
                               carla.Rotation(yaw=float(-np.rad2deg(self.yaw + yaw))))

    def find_back(self, x, y):
        """Right-handed map position of a point of this frame, as another Frame wants it."""
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y

    def find(self, x, y):
        """Position in this frame of a CARLA location."""
        dx, dy = x - self.x, -y - self.y
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return np.array([c * dx + s * dy, -s * dx + c * dy])


@contextmanager
def plane_world(port=2000, rendering=False):
    """Flat empty road in synchronous mode; the server goes back to free running afterwards."""
    client = carla.Client("127.0.0.1", port)
    client.set_timeout(60.0)
    world = client.generate_opendrive_world(PLANE, carla.OpendriveGenerationParameters(
        vertex_distance=2.0, max_road_length=50.0, wall_height=0.0, additional_width=0.0,
        smooth_junctions=True, enable_mesh_visibility=True))
    with stepping(world, rendering):
        yield world


@contextmanager
def stepping(world, rendering=False):
    """Synchronous mode: the world waits for our tick. Afterwards it runs freely again."""
    settings = world.get_settings()
    settings.synchronous_mode, settings.fixed_delta_seconds = True, CONTROL_DT
    settings.substepping, settings.max_substep_delta_time, settings.max_substeps = True, 0.005, 10
    settings.no_rendering_mode = not rendering
    world.apply_settings(settings)
    try:
        yield
    finally:
        settings.synchronous_mode, settings.fixed_delta_seconds = False, None
        settings.no_rendering_mode = False
        world.apply_settings(settings)


class Vehicle:
    """CARLA car seen as a rear-axle State in `frame`. `at` is where it appears there."""

    def __init__(self, world, blueprint="vehicle.tesla.model3", frame=Frame(), at=(0.0, 0.0)):
        self.world, self.frame = world, frame
        spawn = frame.place(*at, z=0.5)
        blueprint = world.get_blueprint_library().find(blueprint)
        blueprint.set_attribute("color", "255,255,255")
        self.actor = world.spawn_actor(blueprint, spawn)
        for _ in range(40):
            self.advance()
        physics, middle = self.actor.get_physics_control(), frame.find(self.actor.get_location().x, self.actor.get_location().y)
        wheels = [frame.find(w.position.x / 100.0, w.position.y / 100.0) - middle for w in physics.wheels]
        self.physics = physics
        self.wheelbase = wheels[0][0] - wheels[2][0]
        self.track = wheels[0][1] - wheels[1][1]
        self.rear_offset = -wheels[2][0]
        self.max_wheel_angle = np.deg2rad(physics.wheels[0].max_steer_angle)
        self.pedals = PedalMap() if PEDAL_MAP.exists() else None  # The first measurement makes it.
        self.curve = np.array([(p.x / 3.6, p.y) for p in physics.steering_curve]).T

    def advance(self, *others):
        """Move the world, and every car in it that is listed here, by one control period."""
        self.world.tick()
        for car in (self, *others):
            car.now = None

    def place(self, x=0.0, y=0.0):
        """Stop and put the rear axle at (x, y), heading along the road."""
        zero = carla.Vector3D()
        self.actor.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
        for _ in range(10):
            self.actor.set_target_velocity(zero)
            self.actor.set_target_angular_velocity(zero)
            self.advance()
        self.actor.set_transform(self.frame.place(x + self.rear_offset, y, z=0.05))
        for _ in range(10):
            self.advance()

    def start(self, y, v, run_up=35.0):
        """Reach speed v on a straight run-up and return as the rear axle passes x = 0."""
        self.place(-run_up, y)
        while (now := self.state()).x < 0.0:
            self.tick(2.0 * (v - now.v), 0.0)

    def state(self) -> State:
        """Rear-axle state. `steer` is the angle the car is turning with, which lags behind the wheels."""
        if self.now is None:
            self.now = self.read()
        return self.now

    def read(self) -> State:
        pose, velocity = self.actor.get_transform(), self.actor.get_velocity()
        on_map = -np.deg2rad(pose.rotation.yaw)
        v = float(np.cos(on_map) * velocity.x - np.sin(on_map) * velocity.y)
        yaw = on_map - self.frame.yaw
        x, y = self.frame.find(pose.location.x, pose.location.y) - self.rear_offset * np.array([np.cos(yaw), np.sin(yaw)])
        steer = np.arctan(self.wheelbase * self.yaw_rate() / v) if v > 1.0 else self.wheel_angle()
        return State(float(x), float(y), float(wrap_angle(yaw)), v, float(steer))

    def wheel_angle(self):
        """Bicycle-model angle of the two front wheels: the mean of their cotangents (Ackermann)."""
        left, right = (-np.deg2rad(self.actor.get_wheel_steer_angle(w)) for w in (
            carla.VehicleWheelLocation.FL_Wheel, carla.VehicleWheelLocation.FR_Wheel))
        if min(abs(left), abs(right)) < 1e-4:
            return float((left + right) / 2.0)
        return float(np.arctan(2.0 / (1.0 / np.tan(left) + 1.0 / np.tan(right))))

    def yaw_rate(self):
        return -np.deg2rad(self.actor.get_angular_velocity().z)

    def steer_input(self, steer, v):
        """Turn a bicycle-model angle into CARLA's [-1, 1] input, which sets the inner wheel."""
        inner = np.arctan(np.tan(abs(steer)) / (1.0 - self.track / (2.0 * self.wheelbase) * np.tan(abs(steer))))
        limit = self.max_wheel_angle * np.interp(abs(v), *self.curve)
        return float(-np.sign(steer) * min(inner / limit, 1.0))

    def press(self, pedal, steer):
        """Hold a pedal (throttle positive, brake negative) and a steering angle for one control period."""
        self.command(pedal, steer)
        self.advance()

    def command(self, pedal, steer):
        """Set the controls without moving the world on."""
        steer = np.clip(steer, -MAX_STEER, MAX_STEER)
        self.actor.apply_control(carla.VehicleControl(
            throttle=float(np.clip(pedal, 0.0, 1.0)), brake=float(np.clip(-pedal, 0.0, 1.0)),
            steer=self.steer_input(steer, self.state().v)))

    def tick(self, accel, steer):
        self.ask(accel, steer)
        self.advance()

    def ask(self, accel, steer):
        self.command(self.pedals(accel, self.state().v), steer)
