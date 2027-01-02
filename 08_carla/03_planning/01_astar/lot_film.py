"""Cameras for the films of the parking lot: one behind the car, one that hangs over the lot."""
import queue

import carla
import numpy as np

import lot
from film import EVERY, SIZE, chase_camera, save_film


class Hanging:
    """Camera at (x, y, z) in the lot looking at (to_x, to_y) on the ground."""

    def __init__(self, world, x, y, z, to_x, to_y, size=SIZE, fov=70):
        blueprint = world.get_blueprint_library().find("sensor.camera.rgb")
        for key, value in dict(image_size_x=size[0], image_size_y=size[1], fov=fov, exposure_compensation=-1.0, bloom_intensity=0.0).items():
            blueprint.set_attribute(key, str(value))
        flat = np.hypot(to_x - x, to_y - y)
        place = lot.frame().place(x, y, np.arctan2(to_y - y, to_x - x), z=z)
        place.rotation.pitch = float(-np.rad2deg(np.arctan2(z, flat)))
        self.world, self.queue, self.actor = world, queue.Queue(), world.spawn_actor(blueprint, place)
        self.actor.listen(self.queue.put)

    def read(self):
        frame = self.world.get_snapshot().frame
        while (data := self.queue.get(timeout=20.0)).frame < frame:
            pass
        return data


def watched(car, camera, every=EVERY, paint=None):
    """Let a slow_drive.Real keep a picture of every few steps. Returns the growing list. `paint` draws lines just before each picture."""
    frames, count = [], [0]

    def look():
        count[0] += 1
        data = camera.read()
        if paint and count[0] % every >= every - 3:
            paint()
        if count[0] % every == 0:
            frames.append(np.frombuffer(data.raw_data, np.uint8).reshape(data.height, data.width, 4)[:, :, 2::-1].copy())

    car.watch = look
    return frames


def line(world, points, color, frame=None, z=0.25, width=0.06):
    """Draw a path on the ground for a moment, for the camera only. Lines thinner than two pixels do not survive save_film, and in daylight every colour comes out white."""
    frame = frame or lot.frame()
    spots = [frame.place(x, y, z=z).location for x, y in points]
    for a, b in zip(spots, spots[1:]):
        world.debug.draw_line(a, b, width, carla.Color(*color), 0.2)


def remove(world, *cameras):
    for camera in cameras:
        camera.actor.stop()
    world.tick()
    for camera in cameras:
        camera.actor.destroy()


def save_small(file, films, names, limit=1.5e6):
    """save_film with as many colours and pictures as fit into `limit` bytes."""
    for stride, colors in ((1, 48), (1, 32), (1, 24), (2, 48), (2, 32), (2, 24), (3, 32), (3, 24)):
        save_film(file, [f[::stride] for f in films], names, colors=colors, milliseconds=min(250 * stride, 400))
        if file.stat().st_size <= limit:
            return
