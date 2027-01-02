"""Drive a planned path slowly, forwards and backwards: the CARLA car and a kinematic model of it, used the same way.

Backwards, the rear axle moves as if a car faced the other way and steered to the other side. So the Pure Pursuit of topic 02-02
gets the state turned by half a circle, and its steering angle changes sign.
"""
import pathlib
import sys
from dataclasses import replace

import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "02_control" / "02_pure_pursuit")]

from adlab.path import Path
from adlab.simulation import CONTROL_DT, PHYSICS_DT
from adlab.vehicle import State, VehicleParams, step, wrap_angle
from pure_pursuit import PurePursuit
from twin import TwinParams

CAR = TwinParams()
COLUMNS = ("t", "x", "y", "yaw", "v", "steer", "lateral", "leg")
SLOW_DOWN = 0.8  # Deceleration towards the end of a leg [m/s^2].
KP, KI, HOLD = 0.8, 0.3, 0.25  # Pedal per speed error, its integral, and the throttle that just fails to move the car. Chosen on a straight in the empty aisle.
RISE = 1.0  # The wanted speed grows this fast, so that the integral does not wind up while the car gets going [m/s^2].


def legs_of(poses):
    """Cut poses (x, y, yaw) where the car changes direction. Returns [(direction, points)]."""
    poses = np.asarray(poses)
    move = np.diff(poses[:, :2], axis=0)
    keep = np.hypot(*move.T) > 1e-6
    first, move = poses[:-1][keep], move[keep]
    last = poses[1:][keep]
    sign = np.sign(move[:, 0] * np.cos(first[:, 2]) + move[:, 1] * np.sin(first[:, 2]))
    cuts = np.flatnonzero(np.diff(sign)) + 1
    return [(float(signs[0]), np.vstack([a[:1, :2], b[:, :2]])) for signs, a, b in zip(*(np.split(v, cuts) for v in (sign, first, last)))]


def extended(points, length):
    """The leg as a Path that goes straight on past its end, so that Pure Pursuit always has a goal point. Returns it and the true end."""
    points = points[np.append(np.hypot(*np.diff(points, axis=0).T) > 1e-6, True)]  # RRT may end twice at the goal.
    path = Path.from_xy(*points.T, spacing=0.05)
    way = points[-1] - points[-2]
    far = points[-1] + length * way / np.hypot(*way)
    return Path.from_xy(*np.vstack([points, far]).T, spacing=0.05), path.s[-1]


def drive(car, legs, speeds=(3.0, 1.0), lookahead=3.0, max_time=150.0):
    """Follow the legs. `speeds` are those forwards and backwards. Returns rows of COLUMNS, which end early when the car is stuck."""
    pursuit, rows, t = PurePursuit(CAR.wheelbase, lookahead), [], 0.0
    for number, (direction, points) in enumerate(legs):
        path, end = extended(points, 2.0 * lookahead)
        top, settled, still = speeds[0] if direction > 0 else speeds[1], 0, 0
        while t < max_time:
            state = car.state()
            seen = state if direction > 0 else replace(state, yaw=wrap_angle(state.yaw + np.pi))
            left = end - path.s[path.nearest_index(seen)]
            steer = direction * pursuit(seen, path)[1]
            rows.append((t, state.x, state.y, state.yaw, state.v, car.wheel_angle(), path.errors(seen)[0], number))
            t += CONTROL_DT
            if left < 0.03 or (left < 0.3 and abs(state.v) < 0.02):
                break
            still = still + 1 if abs(state.v) < 0.03 else 0
            if still > 4.0 / CONTROL_DT:
                return np.array(rows)
            settled += 1
            if settled <= 10:  # Turn the wheels before rolling.
                car.roll(0.0, steer)
            else:
                car.roll(direction * min(top, np.sqrt(2.0 * SLOW_DOWN * max(left, 0.0)) + 0.05), steer)
        while abs(car.state().v) > 0.02 and t < max_time + 5.0:
            car.roll(0.0, car.last)
            state = car.state()
            rows.append((t, state.x, state.y, state.yaw, state.v, car.wheel_angle(), rows[-1][6], number))
            t += CONTROL_DT
    return np.array(rows)


class Model:
    """Kinematic bicycle with the measured wheelbase and steering rate, whose speed reaches the wanted one with a short lag."""
    params = VehicleParams(CAR.wheelbase, 0.02, CAR.max_steer, CAR.max_steer_rate)

    def put(self, x, y, yaw):
        self.now, self.last = State(x, y, yaw), 0.0

    def state(self):
        return self.now

    def wheel_angle(self):
        return self.now.steer

    def roll(self, speed, steer):
        self.last = steer
        for _ in range(round(CONTROL_DT / PHYSICS_DT)):
            self.now = step(self.now, np.clip((speed - self.now.v) / 0.2, -3.0, 2.0), steer, self.params, PHYSICS_DT)


class Real:
    """A bridge Vehicle that can also roll backwards. A collision sensor counts what it touches."""

    def __init__(self, car):
        import carla
        self.car, self.carla, self.touched, self.watch = car, carla, [], None  # `watch` is called after every step while driving.
        blueprint = car.world.get_blueprint_library().find("sensor.other.collision")
        self.sensor = car.world.spawn_actor(blueprint, carla.Transform(), car.actor)
        self.sensor.listen(lambda event: self.touched.append((event.other_actor.id, event.other_actor.type_id)))
        self.wheel_angle = car.wheel_angle

    def put(self, x, y, yaw):
        """Stand still with the rear axle at (x, y)."""
        car, zero = self.car, self.carla.Vector3D()
        place = car.frame.place(x + car.rear_offset * np.cos(yaw), y + car.rear_offset * np.sin(yaw), yaw, z=0.3)
        for k in range(40):
            car.actor.apply_control(self.carla.VehicleControl(brake=1.0, hand_brake=True))
            if k < 2:
                car.actor.set_transform(place)
            if k < 10:
                car.actor.set_target_velocity(zero)
                car.actor.set_target_angular_velocity(zero)
            car.advance()
        self.integral, self.wanted, self.last, self.way = 0.0, 0.0, 0.0, 1.0
        self.touched.clear()

    def state(self):
        return self.car.state()

    def roll(self, speed, steer):
        """One control period towards a signed speed. Speed 0 brakes."""
        self.last = steer
        steer = np.clip(steer, -CAR.max_steer, CAR.max_steer)
        turn = self.car.steer_input(steer, self.car.state().v)
        if speed == 0.0:
            self.integral = self.wanted = 0.0
            self.car.actor.apply_control(self.carla.VehicleControl(brake=0.6, steer=turn, reverse=bool(self.way < 0)))
        else:
            self.way = np.sign(speed)
            self.wanted = min(abs(speed), self.wanted + RISE * CONTROL_DT)
            gap = self.wanted - self.way * self.car.state().v
            self.integral = float(np.clip(self.integral + KI * gap * CONTROL_DT, -0.3, 0.5))
            pedal = HOLD + KP * gap + self.integral
            self.car.actor.apply_control(self.carla.VehicleControl(throttle=float(np.clip(pedal, 0.0, 0.8)), brake=float(np.clip(-pedal, 0.0, 0.8)),
                                                                  steer=turn, reverse=bool(self.way < 0)))
        self.advance()

    def advance(self):
        self.car.advance()
        if self.watch:
            self.watch()

    def remove(self):
        self.sensor.stop()
        self.sensor.destroy()
        self.car.actor.destroy()
