"""The stack of topic 07-01 around the measured car. The car, its sensors and the others come from a `body`: CARLA or the model."""
import pathlib
import sys
from dataclasses import dataclass

import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "08_carla/04_estimation/02_ekf_ukf"), str(ROOT / "08_carla/06_prediction/01_imm"), str(ROOT / "07_integration/01_full_stack")]

import localiser as estimation  # Before `stack`, which puts more folders in front.
import planning
import speed_planner
import stack
import world
from adlab.path import Path
from adlab.simulation import CONTROL_DT, PHYSICS_DT
from adlab.vehicle import State, wrap_angle
from detector import HALF_LENGTH, HALF_WIDTH, fit_box, heading_of, mean_of_points, rotation
from longitudinal import FRONT, REAR, ModelCar
from lqr import LQR
from safety_filter import Limits, rss_barrier, safe_command
from twin import Compensated, Twin, TwinParams

for module in (stack, world):  # Every variant knows the size of the cars; a tape measure is enough for that.
    module.FRONT, module.REAR, module.HALF_WIDTH = FRONT, REAR, HALF_WIDTH
CAR = TwinParams()
OTHER_CAR, PEDESTRIAN = (HALF_LENGTH, HALF_WIDTH), world.PEDESTRIAN
LASER, CENTRE = 1.386, 1.415  # From the rear axle to our laser and to the middle of a car.
GAIN_V = 2.0
FEW, LOST = 5, 5  # Laser points that a sighting needs, and sightings without them before a track is dropped.
GYRO_TRUST = 0.02  # The filter believes the gyro half as much as its noise suggests: CARLA's rate is off while braking in a bend.
COUNTS_ON, ASKS = Limits(brake=4.0), Limits(brake=8.0)  # Topic 08-06: count on little, but use all there is.
ROADS = pathlib.Path(__file__).parent / "results" / "roads.npz"  # Our lane and the other car's route, read from Town10HD.
CROSSWALK, JOIN, END = 53.0, 212.0, 310.0  # Places along our lane [m]: pedestrians, the other car's entry, and the finish.


@dataclass(frozen=True)
class Settings:
    """The full stack has every correction of chapter 08. Each switch takes one away."""
    measured: bool = True  # False: the planner and the braking limits of topic 07-01.
    gyro: bool = True  # False: the localiser of topic 07-01, which gets the turning from the wheel angle and a wheelbase of 2.7 m.
    gains: bool = True  # False: the steering gains of topic 07-01, made for a car that answers in 0.2 s.
    slip: bool = True  # False: the car is believed to move where it points, by the localiser and by the controller.
    track_speed: bool = True  # False: the planned acceleration is requested and never checked.
    box: bool = True  # False: the mean of the laser points is taken for the centre of a car.
    plan_every: int = 4  # Control steps between plans.
    predict: bool = True
    guard: bool = True
    gps_std: float = estimation.GPS_STD


def scene(seed):
    """A pedestrian on the crosswalk, and a car that turns left into our lane at the junction and stops hard once."""
    rng = np.random.default_rng(seed)
    with np.load(ROADS) as data:
        road, route = (Path(*data[name].astype(float)) for name in ("road", "route"))
    walker = world.crossing(road, CROSSWALK, rng.uniform(1.2, 1.8), rng.uniform(0.0, 3.5))
    trigger, cruise, brake_at = JOIN - rng.uniform(65.0, 77.0), rng.uniform(7.0, 9.0), rng.uniform(10.5, 13.0)
    stop = brake_at + cruise / 6.0
    profile = np.array([[0.0, 6.0], [9.0, 6.0], [brake_at, cruise], [stop, 0.0], [stop + 2.0, 0.0], [stop + 7.0, cruise]])
    return road, [walker, world.Actor(route, profile, OTHER_CAR, trigger)]


class Eyes:
    """Turns laser points, given in our body frame, into the centres that the tracks need."""

    def __init__(self, box):
        self.box, self.headings = box, {}

    def centre(self, i, points, view, track, kind):
        spot = view[:2] + rotation(view[2]) @ [LASER, 0.0]
        points = spot + points @ rotation(view[2]).T
        if kind == PEDESTRIAN:
            return mean_of_points(points)
        if track is not None and (i in self.headings or np.hypot(*track.mean[2:]) > 2.0):
            old = self.headings.get(i, np.arctan2(track.mean[3], track.mean[2]))
            self.headings[i] = (old + heading_of(points, old)) / 2.0 if i in self.headings else heading_of(points, old)
        return fit_box(points, spot, self.headings[i]) if self.box and i in self.headings else mean_of_points(points)


GAINS = {v: LQR(CAR.as_vehicle_params(max(v, 5)), float(v), r=stack.STEER_COST) for v in range(1, int(stack.V_MAX) + 2)}


def guard(road, tracks, our_s, v, wanted):
    """The safety filter of topic 07-01 with a reserve: it counts on 4 m/s^2 and may ask for 8."""
    command = wanted
    for track in tracks.values():
        s, d, along, _, half_s, half_d = (float(a[0]) for a in stack.lane_state(road, track, track.now()))
        gap = s - half_s - our_s - FRONT
        if abs(d) < HALF_WIDTH + half_d and s > our_s:
            command = min(command, safe_command(wanted, rss_barrier(stack.DELAY, COUNTS_ON)(gap, v, max(along, 0.0)), stack.ALPHA, ASKS))
    return command


def drive(body, seed, settings=Settings(), end=END, steps=world.STEPS):
    """One drive through the town. Ends at a crash. Returns one dictionary per control step."""
    old = not settings.measured
    stack.LIMITS, stack.search = (Limits(), speed_planner.search) if old else (COUNTS_ON, planning.search)
    watch, hardest = (stack.guard, stack.LIMITS.brake) if old else (guard, ASKS.brake)
    road, actors = scene(seed)
    noise = world.draw_noise(seed, len(actors))
    turning = np.random.default_rng(20_000 + seed).normal(size=steps) * estimation.GYRO_STD
    body.begin(road, actors)
    car = body.state()
    start = np.array([car.x, car.y, car.yaw]) + stack.START_STD * noise["start"]
    plain = stack.Settings(predict=settings.predict, guard=settings.guard)
    if settings.gyro:
        where, odometry = (estimation.Localiser("gyro", settings.slip, settings.gps_std, GYRO_TRUST) for _ in range(2))
        where.start(start)
        odometry.start(np.zeros(3))
    else:
        where = stack.Localiser(start, plain)
    eyes, tracks, missed, going_first, accel, reference, rows = Eyes(settings.box), {}, {}, set(), 0.0, None, []
    for k in range(steps):
        t, car = k * CONTROL_DT, body.state()
        true_s, lateral, _ = (float(a[0]) for a in stack.to_lane(road, [car.x, car.y]))
        gaps = [world.clearance(car, [a]) for a in actors]
        gap = min(gaps)
        if true_s > end:
            break
        # 1. Localise.
        v = car.v + stack.SPEED_STD * noise["wheel"][k, 0]
        wheel = body.wheel_angle() + stack.STEER_STD * noise["wheel"][k, 1]
        gyro = body.gyro() + turning[k]
        fix = body.gps() + settings.gps_std * noise["gps"][k] if k and k % stack.GPS_EVERY == 0 else None
        if k and settings.gyro:
            where.step(v, wheel, gyro, fix)
            odometry.step(v, wheel, gyro)
        elif k:
            where.step(np.array([v, wheel]), fix)
        pose, view = where.x, odometry.x if settings.gyro else where.odometry
        # 2. Track.
        if k % stack.SIGHT_EVERY == 0:
            for i, points in enumerate(body.look()):
                if len(points) < FEW or np.hypot(*points.mean(axis=0)) > stack.SIGHT_RANGE:
                    missed[i] = missed.get(i, 0) + 1
                    if missed[i] > LOST:
                        tracks.pop(i, None)
                    continue
                missed[i] = 0
                z = eyes.centre(i, points, view, tracks.get(i), actors[i].half_size)
                if i in tracks:
                    tracks[i].see(z)
                else:
                    tracks[i] = stack.Track(z, actors[i].half_size)
        for one in tracks.values():
            one.shift = (view.copy(), pose.copy())
        our_s = float(stack.to_lane(road, pose[:2])[0][0])
        # 3. Predict and plan. The plan continues from the speed we should have, unless we are far from it.
        if reference is None or abs(reference - v) > 1.0 or not settings.track_speed:
            reference = v
        if k % settings.plan_every == 0:
            plan, going_first, _ = stack.plan_speed(road, tracks, going_first, our_s, reference, accel, plain)
            planned_at = k
        wanted = -stack.LIMITS.brake if plan is None else float(plan[min(int((k - planned_at) * CONTROL_DT / stack.KNOT + 1e-9), len(plan) - 1)])
        # 4. Guard, steer, move.
        accel = watch(road, tracks, our_s, v, wanted) if settings.guard else wanted
        ask = float(np.clip(accel + GAIN_V * (reference - v), -hardest, stack.LIMITS.accel)) if settings.track_speed else accel
        if accel < wanted - 1e-6:
            ask = min(ask, accel)  # Nothing may soften the guard.
        bend = np.arctan(CAR.wheelbase * gyro / v) if settings.gains and v > 1.0 else wheel
        own = State(float(pose[0]), float(pose[1]), float(wrap_angle(pose[2])), float(v), float(bend))
        lqr = (GAINS if settings.gains else stack.GAINS)[int(np.clip(round(v), 1, stack.V_MAX + 1))]
        _, steer = (Compensated(lqr) if settings.slip else lqr)(own, road)
        rows.append({"t": t, "truth": [car.x, car.y, car.yaw], "estimate": list(pose), "v": car.v, "s": true_s, "lateral": lateral, "wanted": wanted,
                     "accel": accel, "lost": plan is None, "gap": gap, "gaps": gaps, "actors": [a.pose() for a in actors], "steer": body.wheel_angle(),
                     "tracks": [list(tracks[i].now()[0][:2]) if i in tracks else [np.nan, np.nan] for i in range(len(actors))]})
        if gap <= 0.0:
            break
        reference = max(reference + accel * CONTROL_DT, 0.0)
        for actor in actors:
            actor.advance(t, true_s, CONTROL_DT)
        body.move(ask, steer)
    return rows


def summary(rows, end=END):
    road = scene(0)[0]
    truth, guess = (np.array([r[key][:2] for r in rows]) for key in ("truth", "estimate"))
    yaw = stack.to_lane(road, truth)[2]
    believed = stack.to_lane(road, guess)[1]
    missed = np.sum((guess - truth) * np.column_stack([-np.sin(yaw), np.cos(yaw)]), axis=1)
    size = lambda x: float(np.sqrt(np.mean(np.square(x))))
    return stack.summary(rows, end) | {"estimation": size(missed), "control": size(believed), "wheel": float(np.rad2deg(size(np.diff([r["steer"] for r in rows]) / CONTROL_DT))),
                                       "lost": float(CONTROL_DT * sum(r["lost"] for r in rows)),
                                       "left": max(abs(r["lateral"]) for r in rows) > world.HALF_LANE - HALF_WIDTH,
                                       "rms": float(np.sqrt(np.mean([r["lateral"] ** 2 for r in rows]))),
                                       "yaw": float(np.rad2deg(np.sqrt(np.mean([(r["estimate"][2] - r["truth"][2]) ** 2 for r in rows])))),
                                       "walker": min(r["gaps"][0] for r in rows), "car": min(r["gaps"][1] for r in rows)}


class ModelBody(Twin):
    """The measured model: tyres of topic 08-01, pedals of topic 08-05, and a flat laser that sees the near sides."""

    def begin(self, road, actors):
        self.start(0.0, stack.CRUISE)
        self.pedals, self.actors = ModelCar(), actors
        self.pedals.start(stack.CRUISE)

    def state(self):
        return super().state() if self.v > 1.0 else State(self.x, self.y, float(wrap_angle(self.yaw)), self.v, self.wheel)

    def gyro(self):
        return self.yaw_rate

    def gps(self):
        return np.array([self.x, self.y])

    def move(self, accel, steer):
        before = self.pedals.v
        self.pedals.tick(accel)
        mean = (self.pedals.v - before) / CONTROL_DT
        if self.v > 3.0:
            self.tick(mean, steer)
        else:  # Too slow for slip angles to matter, and for their equations to be stable.
            self.wheel, self.rear_vy = float(np.clip(steer, -CAR.max_steer, CAR.max_steer)), 0.0
            for _ in range(round(CONTROL_DT / PHYSICS_DT)):
                self.v = max(self.v + mean * PHYSICS_DT, 0.0)
                self.yaw_rate = self.v * np.tan(self.wheel) / CAR.wheelbase
                self.yaw += self.yaw_rate * PHYSICS_DT
                self.x += self.v * np.cos(self.yaw) * PHYSICS_DT
                self.y += self.v * np.sin(self.yaw) * PHYSICS_DT
        self.v = self.pedals.v

    def look(self):
        turn, seen = rotation(self.yaw), []
        eye = np.array([self.x, self.y]) + turn @ [LASER, 0.0]
        for actor in self.actors:
            x, y, yaw = actor.pose()
            a, b = actor.half_size
            local = rotation(yaw).T @ (eye - [x, y])
            line, sides = np.linspace(-1.0, 1.0, 40), []
            if abs(local[0]) > a:
                sides.append(np.column_stack([np.full(40, np.sign(local[0]) * a), line * b]))
            if abs(local[1]) > b:
                sides.append(np.column_stack([line * a, np.full(40, np.sign(local[1]) * b)]))
            points = np.vstack(sides) if sides else np.zeros((0, 2))
            seen.append(([x, y] + points @ rotation(yaw).T - eye) @ turn)
        return seen
