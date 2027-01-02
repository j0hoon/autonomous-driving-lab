"""Record the CARLA camera with the next three seconds as the two models see them, drawn on the road."""
import argparse

import carla
import numpy as np
from PIL import Image, ImageDraw

import run
import town
from bridge import Vehicle
from film import EVERY, Filmed, chase_camera, save_film
from integrators import midpoint
from replay import CAR, PurePursuit, dynamic, kinematic
from sensors import attached
from twin import Compensated, closed_loop

SIZE = (400, 226)
SPEED, AHEAD, FIRST, LAST = 25.0, 60, 290.0, 500.0  # Control periods ahead, and the piece of road that is shown [m].


class Drawn(Filmed):
    """Draws on every picture where the car would go if speed and wheels stayed as they are."""

    def __init__(self, car, camera):
        super().__init__(car, camera)
        self.map = car.world.get_map()

    def tick(self, accel, steer):
        super().tick(accel, steer)
        if self.count % EVERY:
            return
        s = self.state()
        now = np.array([s.x, s.y, s.yaw, s.v, self.car.yaw_rate(), self.wheel_angle()])
        rows, slide = np.tile(now, (AHEAD + 1, 1)), np.full(AHEAD + 1, -CAR.slip(now[4] / s.v, s.v) * s.v)
        sheet = Image.fromarray(self.frames[-1])
        to_camera = np.array(self.camera.actor.get_transform().get_inverse_matrix())
        for model, color in ((lambda k: kinematic(midpoint, rows, 0, k), (230, 20, 20)), (lambda k: dynamic(rows, 0, k, slide), (0, 220, 70))):
            points = [self.in_picture(to_camera, model(k)) for k in range(6, AHEAD + 1, 3)]
            ImageDraw.Draw(sheet).line(points, fill=color, width=3)
        self.frames[-1] = np.array(sheet)

    def in_picture(self, to_camera, pose):
        """Pixel of a point on the road: x is forwards, y to the right and z up for the camera."""
        place = self.car.frame.place(pose[0], pose[1]).location
        place.z = self.map.get_waypoint(place).transform.location.z
        x, y, z, _ = to_camera @ np.array([place.x, place.y, place.z, 1.0])
        focal = SIZE[0] / 2.0 / np.tan(np.deg2rad(75.0) / 2.0)  # Field of view of film.chase_camera.
        return SIZE[0] / 2.0 + focal * y / x, SIZE[1] / 2.0 - focal * z / x


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    with town.town_world(args.port, town.HIGHWAY.town, rendering=True) as world:
        frame, path = town.lane(world, town.HIGHWAY)
        world.set_weather(carla.WeatherParameters.ClearNoon)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        try:
            camera = chase_camera(car, SIZE)
            with attached(camera):
                filmed = Drawn(car, camera)
                controller = Compensated(PurePursuit(CAR.wheelbase, 15.0))
                keep = []
                closed_loop(filmed, lambda state, path: (keep.append(path.s[path.nearest_index(state)]), controller(state, path))[1], path, 0.0, SPEED, max_time=40.0)
        finally:
            car.actor.destroy()
    shown = [one for one, s in zip(filmed.frames, keep[EVERY - 1::EVERY]) if FIRST < s < LAST]
    save_film(run.RESULTS / "carla.gif", [shown], ["3 s ahead: kinematic (red), tyre model (green)"], colors=48)
