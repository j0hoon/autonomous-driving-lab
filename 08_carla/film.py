"""Record the CARLA camera while two controllers return to the path from 3 m away."""
import argparse
import pathlib
import queue
import sys

import carla
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(pathlib.Path(__file__).parent / "02_controller_comparison"))
import run
from bridge import Vehicle, plane_world
from twin import closed_loop

SIZE = (360, 200)


class Filmed:
    """A Vehicle whose every third tick also stores a camera frame."""

    def __init__(self, car):
        self.car, self.frames, self.images, self.count = car, [], queue.Queue(), 0
        blueprint = car.world.get_blueprint_library().find("sensor.camera.rgb")
        for key, value in (("image_size_x", SIZE[0]), ("image_size_y", SIZE[1]), ("fov", 70)):
            blueprint.set_attribute(key, str(value))
        self.camera = car.world.spawn_actor(
            blueprint, carla.Transform(carla.Location(-8.0, 0.0, 4.5), carla.Rotation(pitch=-20.0)), car.actor)
        self.start, self.state, self.wheel_angle = car.start, car.state, car.wheel_angle
        self.camera.listen(lambda image: self.images.put(bytes(image.raw_data)))  # Copy before CARLA frees it.

    def tick(self, accel, steer):
        while not self.images.empty():
            self.images.get()
        self.car.tick(accel, steer)
        self.count += 1
        image = self.images.get(timeout=10.0)
        if self.count % 3 == 0:
            self.frames.append(np.frombuffer(image, np.uint8).reshape(SIZE[1], SIZE[0], 4)[:, :, 2::-1])


def draw_path(world, path, origin):
    points = [carla.Location(float(origin[0] + x), float(-origin[1] - y), 0.05)
              for x, y in zip(path.x[::10], path.y[::10])]
    for a, b in zip(points, points[1:]):
        world.debug.draw_line(a, b, 0.06, carla.Color(20, 80, 220), 0.0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    port = parser.parse_args().port
    path, y0 = run.SCENARIOS["s_curve, 3 m offset"]
    films = []
    with plane_world(port, rendering=True) as world:
        filmed = Filmed(Vehicle(world))
        world.set_weather(carla.WeatherParameters.ClearNoon)
        draw_path(world, path, filmed.car.origin)
        for name in ("LQR", "MPC"):
            filmed.frames = []
            closed_loop(filmed, run.controller("nominal", "measured", name), path, y0, run.SPEED, max_time=5.0)
            films.append(filmed.frames)
        filmed.camera.stop()
    sheets = []
    for left, right in zip(*films):
        sheet = Image.fromarray(np.hstack([left, right]))
        for x, name in ((8, "LQR"), (SIZE[0] + 8, "MPC")):
            ImageDraw.Draw(sheet).text((x, 6), name, fill="white", font_size=18, stroke_width=2, stroke_fill="black")
        sheets.append(sheet.quantize(96, dither=Image.Dither.NONE))
    sheets[0].save(run.RESULTS / "carla.gif", save_all=True, append_images=sheets[1:], duration=150, loop=0)
