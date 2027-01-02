"""The whole stack in one loop: localise, track, predict, plan the speed, steer, and guard. Every part comes from its own chapter."""
import pathlib
import sys
from dataclasses import dataclass, replace

import numpy as np

ROOT = pathlib.Path(__file__).parents[2]
for topic in ("02_control/04_lqr", "02_control/07_safety_filter", "03_planning/07_speed_planning", "04_estimation/02_ekf_ukf", "06_prediction/01_imm"):
    sys.path.insert(0, str(ROOT / topic))

from adlab.simulation import CONTROL_DT, PHYSICS_DT
from adlab.vehicle import State, VehicleParams, step
from filters import EKF, correct, motion
from imm import IMM, turning
from lqr import LQR
from safety_filter import Limits, rss_barrier, rss_distance, safe_command
from speed_planner import HORIZON, KNOT, PASS, TIMES, Blocked, corridor, search, smooth
from world import CAR, FRONT, HALF_LANE, HALF_WIDTH, PEDESTRIAN, REAR, STEPS, clearance, draw_noise

PARAMS, LIMITS = VehicleParams(), Limits()
GPS_EVERY, SIGHT_EVERY, PLAN_EVERY = 4, 2, 10  # Control steps of 0.05 s between GPS fixes, sightings and plans.
SPEED_STD, STEER_STD, SIGHT_STD, SIGHT_RANGE = 0.2, np.deg2rad(0.5), 0.3, 60.0
WHEEL_COV = np.diag([SPEED_STD**2, STEER_STD**2])
START_STD = np.array([0.3, 0.3, np.deg2rad(1.0)])
CRUISE, V_MAX, DELAY, ALPHA = 10.0, 12.0, 0.5, 2.0
STEER_COST = 10.0  # Ten times the default of topic 02-04: the error now contains estimation noise.
PEDESTRIAN_ACCEL, CAR_ACCEL = 1.5, 2.0  # How suddenly others may change their motion.
SIDE, LATE = 0.5, 0.5  # Spare metres beside us, and spare seconds after something has left our lane.
COMFORT = 3.0  # Braking we accept in order to change our mind [m/s^2].
FULL, TIGHT = (2.0, 1.5), (0.5, 0.2)  # Spare metres, and spare seconds before something enters our lane.


@dataclass(frozen=True)
class Settings:
    gps_std: float = 0.5
    gps_bias: tuple = (0.0, 0.0)  # Constant GPS offset in the map.
    localise: str = "ekf"  # "ekf", "gps" (latest fix, perfect heading) or "truth"
    predict: bool = True  # False: everything is expected to stay where it is.
    guard: bool = True  # False: the planned acceleration goes straight to the car.
    commit: bool = True  # False: a decision to go first must win the full margins again at every plan.
    smooth_frame: bool = True  # False: others are tracked in map coordinates, which jump with every GPS fix.
    shared: bool = False  # True: positions of others arrive in map coordinates instead of from our own sensor.
    cruise: float = CRUISE


class Localiser:
    """EKF of topic 04-02 on [x, y, yaw]: wheel speed and steering angle move it, GPS fixes correct it.

    `odometry` integrates the same wheels without GPS: it drifts, but it never jumps.
    """

    def __init__(self, start, settings):
        self.x, self.P, self.settings, self.filter = np.array(start), np.diag(START_STD**2), settings, EKF()
        self.odometry = np.zeros(3)

    def step(self, wheel, fix):
        self.odometry = motion(self.odometry, wheel, PARAMS.wheelbase, CONTROL_DT)
        self.x, self.P = self.filter.predict(self.x, self.P, wheel, PARAMS.wheelbase, CONTROL_DT, WHEEL_COV)
        if fix is not None:
            S = self.P[:2, :2] + max(self.settings.gps_std, 0.05) ** 2 * np.eye(2)
            self.x, self.P = correct(self.x, self.P, fix - self.x[:2], S, self.P[:, :2])


class Track:
    """IMM of topic 06-01 for one object; a pedestrian only walks straight.

    The filter lives in the frame the sightings arrive in. `shift` holds the two poses of our car, in that frame and on
    the map, that carry its states over to the map.
    """

    def __init__(self, z, kind):
        self.kind = kind
        rates, accel, switch, speed = ([0.0], PEDESTRIAN_ACCEL, 0.0, 2.0) if kind == PEDESTRIAN else ([0.0, 0.6, -0.6], CAR_ACCEL, 0.02, 8.0)
        self.filter = IMM(np.r_[z, 0.0, 0.0], np.diag([SIGHT_STD**2] * 2 + [speed**2] * 2), rates, accel, SIGHT_EVERY * CONTROL_DT, SIGHT_STD, switch)
        self.mean, self.shift = np.r_[z, 0.0, 0.0], (np.zeros(3), np.zeros(3))

    def see(self, z):
        self.mean, _ = self.filter.step(z)

    def on_map(self, states):
        before, after = self.shift
        turn = after[2] - before[2]
        R = np.array([[np.cos(turn), -np.sin(turn)], [np.sin(turn), np.cos(turn)]])
        return np.column_stack([after[:2] + (states[:, :2] - before[:2]) @ R.T, states[:, 2:] @ R.T])

    def now(self):
        return self.on_map(self.mean[None])

    def future(self, seconds):
        """Position and velocity after every given time. Models turn for 2 s at most: nobody circles forever."""
        states = []
        for t in seconds:
            bend = min(t, 2.0)
            states.append(self.filter.weights @ np.array([turning(0.0, t - bend) @ turning(rate, bend) @ x
                                                          for rate, x in zip(self.filter.rates, self.filter.x)]))
        return self.on_map(np.array(states))


def to_lane(path, xy):
    """Arc length, offset and road heading of the path point nearest to every position."""
    xy = np.atleast_2d(xy)
    i = np.argmin((path.x - xy[:, :1]) ** 2 + (path.y - xy[:, 1:]) ** 2, axis=1)
    dx, dy, yaw = xy[:, 0] - path.x[i], xy[:, 1] - path.y[i], path.yaw[i]
    return path.s[i] + np.cos(yaw) * dx + np.sin(yaw) * dy, -np.sin(yaw) * dx + np.cos(yaw) * dy, yaw


def extent(track, along, across):
    """Half length along the lane and half width across it of a body that moves with these lane velocities."""
    half_length, half_width = track.kind
    speed = np.hypot(along, across)
    c, s = np.where(speed > 0.5, np.abs(along) / np.maximum(speed, 0.5), 1.0), np.where(speed > 0.5, np.abs(across) / np.maximum(speed, 0.5), 0.0)
    return c * half_length + s * half_width, s * half_length + c * half_width


def lane_state(path, track, states):
    s, d, yaw = to_lane(path, states[:, :2])
    along = np.cos(yaw) * states[:, 2] + np.sin(yaw) * states[:, 3]
    across = -np.sin(yaw) * states[:, 2] + np.cos(yaw) * states[:, 3]
    return s, d, along, across, *extent(track, along, across)


def follows_lane(d, along, across):
    return abs(d) < HALF_LANE and abs(across) < 0.6 * along


def to_blocked(path, track, our_s, v, predict, margins):
    """Part of the ST graph that the expected motion of one object takes, or None."""
    gap, early = margins
    now = track.now()
    s, d, along, across, half_s, half_d = (float(a[0]) for a in lane_state(path, track, now))
    if s + half_s < our_s - REAR:
        return None
    if predict and follows_lane(d, along, across):
        room = s - half_s - our_s - FRONT
        wanted = gap + max(0.0, rss_distance(along, along, DELAY, LIMITS))
        closing = max(v - along, 0.0) ** 2 / (2.0 * 4.0)
        first = max(room - wanted, min(closing + 0.3, room - 0.5))  # Too close already: open the gap over the horizon.
        speed = along + (room - wanted - first) / HORIZON
        return Blocked(0.0, HORIZON, first, first + 500.0, speed)
    states = track.future(TIMES) if predict else np.repeat(now, len(TIMES), axis=0)
    s, d, _, _, half_s, half_d = lane_state(path, track, states)
    inside = np.flatnonzero(np.abs(d) < HALF_WIDTH + half_d + SIDE)
    if len(inside) == 0:
        return None
    a, b = inside[0], inside[-1]
    speed = (s[b] - s[a]) / max(TIMES[b] - TIMES[a], KNOT)
    early = min(early, TIMES[a]) if predict else 0.0
    low, high = s[a] - half_s[a] - gap - our_s - FRONT, s[a] + half_s[a] + gap - our_s + REAR
    return Blocked(TIMES[a] - early, TIMES[b] + LATE, low - early * speed, high - early * speed, speed)


def plan_speed(path, tracks, going_first, our_s, v, accel, settings):
    """Search and smooth of topic 03-07. Returns (accelerations or None, objects we pass before, blocked regions).

    Going first needs the full margins. Once we go first and can no longer stop comfortably, the tight ones are enough.
    Without any plan the tight margins may also be used to stay behind, never to squeeze past. Then whatever we can no longer stop for at all is left
    behind as fast as possible, because braking would end right in its way. Only after that do we brake.
    """
    v = float(np.clip(v, 0.0, V_MAX - 0.01))
    options = {i: [to_blocked(path, one, our_s, v, settings.predict, margins) for margins in (FULL, TIGHT)] for i, one in tracks.items()}
    options = {i: pair for i, pair in options.items() if pair[0]}
    bound = {i for i, (_, tight) in options.items() if i in going_first and tight and tight.low < v**2 / (2.0 * COMFORT)} if settings.commit else set()
    blocked = []
    for attempt in range(3 if settings.commit else 2):
        regions = {}
        for i, (full, tight) in options.items():
            if i in bound or attempt and tight:
                regions[i] = tight if i in bound else replace(tight, high=tight.high + 500.0)
            elif not attempt:
                regions[i] = full
        gone, cruise = set(), settings.cruise
        if attempt == 2:
            gone = {i for i, one in regions.items() if one.start > 0.0 and one.low < v**2 / (2.0 * LIMITS.brake)}
            regions, cruise = {i: one for i, one in regions.items() if i not in gone}, V_MAX
        blocked = list(regions.values())
        found = search(blocked, v, cruise, v_max=V_MAX) if blocked else (np.zeros(len(TIMES) - 1), (), 0.0)
        if found is not None:
            smoothed = smooth(*corridor(blocked, found[1]), v, cruise, accel_start=accel, v_max=V_MAX)
            first = {i for i, side in zip(regions, found[1]) if side == PASS} | gone
            return found[0] if smoothed is None else smoothed[0], first, blocked
    return None, set(), blocked


def guard(path, tracks, our_s, v, wanted):
    """Safety filter of topic 02-07 against everything that is in our lane right now."""
    command = wanted
    for track in tracks.values():
        s, d, along, _, half_s, half_d = (float(a[0]) for a in lane_state(path, track, track.now()))
        gap = s - half_s - our_s - FRONT
        if abs(d) < HALF_WIDTH + half_d and s > our_s:
            command = min(command, safe_command(wanted, rss_barrier(DELAY, LIMITS)(gap, v, max(along, 0.0)), ALPHA, LIMITS))
    return command


GAINS = {speed: LQR(PARAMS, float(speed), r=STEER_COST) for speed in range(1, int(V_MAX) + 2)}


def drive(road, actors, settings=Settings(), seed=0, end=270.0, noise=None, start_speed=CRUISE, steps=STEPS):
    """Run the loop. Returns one dictionary per control step; `truth` and `estimate` are [x, y, yaw]."""
    noise = noise or draw_noise(seed, len(actors))
    car = State(x=float(road.x[0]), y=float(road.y[0]), yaw=float(road.yaw[0]), v=start_speed)
    localiser = Localiser(np.array([car.x, car.y, car.yaw]) + START_STD * noise["start"], settings)
    bias, fix = np.array(settings.gps_bias), None
    tracks, going_first, accel, rows = {}, set(), 0.0, []
    for k in range(steps):
        t = k * CONTROL_DT
        true_s, lateral, _ = (float(a[0]) for a in to_lane(road, [car.x, car.y]))
        if true_s > end:
            break
        # 1. Localise.
        wheel = np.array([car.v + SPEED_STD * noise["wheel"][k, 0], car.steer + STEER_STD * noise["wheel"][k, 1]])
        fresh = k % GPS_EVERY == 0
        if fresh:
            fix = np.array([car.x, car.y]) + bias + settings.gps_std * noise["gps"][k]
        if k:
            localiser.step(wheel, fix if fresh else None)
        pose = {"ekf": localiser.x, "gps": np.r_[fix, car.yaw], "truth": np.array([car.x, car.y, car.yaw])}[settings.localise]
        own = State(float(pose[0]), float(pose[1]), float(pose[2]), float(wheel[0]), float(wheel[1]))
        # 2. Track. Our own sensor measures from the car, so sightings are placed around one of our own poses.
        view = localiser.odometry if settings.smooth_frame and not settings.shared else pose
        if k % SIGHT_EVERY == 0:
            for i, actor in enumerate(actors):
                x, y, _ = actor.pose()
                offset = np.array([x - car.x, y - car.y])
                if np.hypot(*offset) > SIGHT_RANGE:
                    tracks.pop(i, None)
                    continue
                turn = 0.0 if settings.shared else view[2] - car.yaw
                c, s = np.cos(turn), np.sin(turn)
                origin = np.array([car.x, car.y]) if settings.shared else view[:2]
                z = origin + np.array([[c, -s], [s, c]]) @ offset + SIGHT_STD * noise["sight"][k, i]
                if i in tracks:
                    tracks[i].see(z)
                else:
                    tracks[i] = Track(z, actor.half_size)
        for one in tracks.values():
            one.shift = (view, pose)
        our_s = float(to_lane(road, pose[:2])[0][0])
        # 3. Predict and plan.
        if k % PLAN_EVERY == 0:
            plan, going_first, blocked = plan_speed(road, tracks, going_first, our_s, own.v, accel, settings)
            planned_at = k
        wanted = -LIMITS.brake if plan is None else float(plan[min(int((k - planned_at) * CONTROL_DT / KNOT + 1e-9), len(plan) - 1)])
        # 4. Guard, steer, move.
        accel = guard(road, tracks, our_s, own.v, wanted) if settings.guard else wanted
        _, steer = GAINS[int(np.clip(round(own.v), 1, V_MAX + 1))](own, road)
        rows.append({"t": t, "truth": [car.x, car.y, car.yaw], "estimate": pose.copy(), "v": car.v, "steer": car.steer, "s": true_s, "lateral": lateral,
                     "wanted": wanted, "accel": accel, "gap": clearance(car, actors), "actors": [a.pose() for a in actors],
                     "tracks": {i: one.now()[0] for i, one in tracks.items()}, "blocked": blocked, "plan": plan, "first": set(going_first)})
        for _ in range(round(CONTROL_DT / PHYSICS_DT)):
            car = step(car, accel if car.v > 0.0 or accel > 0.0 else 0.0, steer, PARAMS, PHYSICS_DT)
            car = replace(car, v=max(car.v, 0.0))
        for actor in actors:
            actor.advance(t, true_s, CONTROL_DT)
    return rows


def summary(rows, end=270.0):
    gap, lateral = min(r["gap"] for r in rows), max(abs(r["lateral"]) for r in rows)
    return {"finished": rows[-1]["s"] > end - 1.0, "gap": gap, "crash": gap <= 0.0, "lateral": lateral, "left": lateral > HALF_LANE - HALF_WIDTH,
            "time": rows[-1]["t"], "brake": -min(r["accel"] for r in rows), "guarded": float(np.mean([r["accel"] < r["wanted"] - 0.05 for r in rows]))}
