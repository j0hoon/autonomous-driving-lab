"""Record the CARLA camera while an over-tuned and a tuned LQR drive into the first downtown bend."""
import argparse
import pathlib
import sys

import carla
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(pathlib.Path(__file__).parent / "02_controller_comparison"))
import run
import town
from bridge import Vehicle
from sensors import Sensor, attached
from twin import closed_loop

SIZE, EVERY, SPEED = (304, 170), 5, 10.0
FIRST, LAST = 80.0, 150.0  # Piece of the road that is shown [m].


class Filmed:
    """A car that keeps a camera picture of every `EVERY`-th step."""

    def __init__(self, car, camera):
        self.car, self.camera, self.frames, self.count = car, camera, [], 0
        self.start, self.state, self.wheel_angle = car.start, car.state, car.wheel_angle

    def tick(self, accel, steer):
        self.car.tick(accel, steer)
        self.count += 1
        if self.count % EVERY == 0:
            self.frames.append(np.frombuffer(self.camera.read().raw_data, np.uint8).reshape(SIZE[1], SIZE[0], 4)[:, :, 2::-1].copy())  # CARLA frees the buffer.


def draw_path(world, path, frame):
    points = [frame.place(x, y, z=0.05).location for x, y in zip(path.x[::10], path.y[::10])]
    for a, b in zip(points, points[1:]):
        world.debug.draw_line(a, b, 0.05, carla.Color(20, 80, 220), 0.0)


def chase_camera(car, size=SIZE):
    return Sensor(car, "camera.rgb", x=-7.0, z=4.0, pitch=-15.0, image_size_x=size[0], image_size_y=size[1], fov=75,
                  exposure_compensation=-1.0, bloom_intensity=0.0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    films = []
    with town.town_world(args.port, town.DOWNTOWN.town, rendering=True) as world:
        frame, path = town.lane(world, town.DOWNTOWN)
        world.set_weather(carla.WeatherParameters.ClearNoon)
        draw_path(world, path, frame)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        camera = chase_camera(car)
        with attached(camera):
            for drive in (run.nervous(), run.controller(SPEED, "tuned", "LQR")):
                filmed = Filmed(car, camera)
                car.place(-35.0, 0.0)
                closed_loop(filmed, drive, path, 0.0, SPEED, max_time=LAST / SPEED)
                films.append(filmed.frames)
        car.actor.destroy()
    n = round(FIRST / SPEED / 0.05 / EVERY)
    sheets = []
    for left, right in list(zip(*films))[n:]:
        sheet = Image.fromarray(np.hstack([left, right]))
        for x, name in ((8, "LQR, too aggressive"), (SIZE[0] + 8, "LQR, tuned")):
            ImageDraw.Draw(sheet).text((x, 6), name, fill="white", font_size=16, stroke_width=2, stroke_fill="black")
        sheets.append(sheet.quantize(40, dither=Image.Dither.NONE))
    sheets[0].save(run.RESULTS / "carla.gif", save_all=True, append_images=sheets[1:], duration=250, loop=0)
