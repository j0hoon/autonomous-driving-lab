"""Film the roundabout from above: `--part 0.6` and `--part 2.5` record one drive each, `--join` puts them side by side."""
import argparse
import queue

import carla
import numpy as np
from PIL import Image, ImageDraw

from run import RESULTS

SECONDS, EVERY, SIZE = 300.0, 60, (330, 330)  # One picture in 3 s of driving.


def above(frames):
    """Camera over the fountain; its pictures end up in `frames`."""
    def watch(world):
        world.set_weather(carla.WeatherParameters.ClearNoon)
        blueprint, pictures = world.get_blueprint_library().find("sensor.camera.rgb"), queue.Queue()
        for key, value in dict(image_size_x=SIZE[0], image_size_y=SIZE[1], fov=70, exposure_compensation=-1.0, bloom_intensity=0.0, sensor_tick=EVERY * 0.05 - 0.01).items():
            blueprint.set_attribute(key, str(value))
        camera = world.spawn_actor(blueprint, carla.Transform(carla.Location(0.0, 0.0, 43.0), carla.Rotation(pitch=-90.0)))
        camera.listen(pictures.put)

        def each(k):
            if k is None:
                camera.stop()
                camera.destroy()
            while not pictures.empty():
                data = pictures.get()
                frames.append(np.frombuffer(data.raw_data, np.uint8).reshape(data.height, data.width, 4)[:, :, 2::-1].copy())
        return each
    return watch


def join(films, names, file, colors=40, milliseconds=150):
    """Side by side like film.save_film, but the camera does not move: what does not change gets the same colour in all pictures, which keeps the file small."""
    sheets = []
    for pictures in films:
        still = np.median(pictures[::3], axis=0)
        moved = [np.abs(one - still).max(axis=2) > 24 for one in pictures]
        sheets.append([np.where(there[..., None], one, still).astype(np.uint8) for one, there in zip(pictures, moved)])
    images = []
    for pictures in zip(*sheets):
        image, left = Image.fromarray(np.hstack(pictures)), 8
        for one, name in zip(pictures, names):
            ImageDraw.Draw(image).text((left, 6), name, fill="white", font_size=16, stroke_width=2, stroke_fill="black")
            left += one.shape[1]
        images.append(image)
    palette = images[len(images) // 2].quantize(colors)
    images = [image.quantize(palette=palette, dither=Image.Dither.NONE) for image in images]
    images[0].save(file, save_all=True, append_images=images[1:], duration=milliseconds, loop=0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--part", type=float, choices=(0.6, 2.5))
    parser.add_argument("--join", action="store_true")
    parser.add_argument("--keep", default=str(RESULTS / "frames"), help="where the pictures of a part are kept")
    args = parser.parse_args()
    if args.join:
        films = [np.load(f"{args.keep}_{a:g}.npz")["frames"] for a in (0.6, 2.5)]
        join(films, ("a = 0.6, 20x speed", "a = 2.5, 20x speed"), RESULTS / "carla.gif")
    else:
        from measure import ring
        frames = []
        ring(args.port, args.part, SECONDS, above(frames))
        np.savez_compressed(f"{args.keep}_{args.part:g}.npz", frames=np.array(frames))
        print(len(frames), "pictures")
