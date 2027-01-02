"""Record the CARLA camera while two filters drive at 20 m/s towards a lorry that stands in the lane. Also keeps what was left or how hard it was hit."""
import argparse
import json

import carla
import numpy as np

import run
import town
from adlab.simulation import CONTROL_DT
from bridge import Vehicle
from film import EVERY, chase_camera, picture, save_film
from longitudinal import FRONT, RealCar
from sensors import Sensor, attached

SPEED, BEGIN, SECONDS = 20.0, 60.0, 6.0  # The filter takes over BEGIN metres down the road; the last SECONDS are shown.
NAMES = {"blind": "filter of chapter 02", "reserve": "knows delay, keeps reserve"}


def approach(real, rear, name, camera, hits):
    """Only the filter brakes. Returns pictures and rows of time, gap, speed."""
    real.start(SPEED)
    frames, rows, still = [], [], 0
    for k in range(400):
        gap = rear - FRONT - real.car.state().x
        rows.append((k * CONTROL_DT, gap, real.v))
        still += real.v < 0.02
        if still > 25:
            break
        real.tick(run.filtered(name, gap, real.v, 0.0) if not hits else -8.0)
        if k % EVERY == 0:
            frames.append(picture(camera))
    return frames[-round(SECONDS / CONTROL_DT / EVERY):], rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    films, kept = [], {}
    with town.town_world(args.port, town.STRAIGHT.town, rendering=True) as world:
        frame, _ = town.lane(world, town.STRAIGHT)
        world.set_weather(carla.WeatherParameters.ClearNoon)
        for name in NAMES:
            lorry = world.spawn_actor(world.get_blueprint_library().find("vehicle.carlamotors.carlacola"), frame.place(190.0, 0.0, z=0.5))
            car = Vehicle(world, frame=frame, at=(-35.0, 0.0))
            try:
                lorry.apply_control(carla.VehicleControl(hand_brake=True))
                rear = frame.find(lorry.get_location().x, lorry.get_location().y)[0] + lorry.bounding_box.location.x - lorry.bounding_box.extent.x
                camera, touch, hits = chase_camera(car), Sensor(car, "other.collision"), []
                touch.actor.stop()
                touch.actor.listen(hits.append)
                with attached(camera, touch):
                    frames, rows = approach(RealCar(car, begin=BEGIN), rear, name, camera, hits)
                films.append(frames)
                rows = np.array(rows)
                before = rows[:, 2][max(np.flatnonzero(rows[:, 1] > 0.0))]
                kept[name] = {"gap": float(rows[:, 1].min()), "hit": bool(hits), "speed": float(before) if hits else 0.0}
                print(name, kept[name])
            finally:
                car.actor.destroy()
                lorry.destroy()
    (run.RESULTS / "truck.json").write_text(json.dumps(kept), encoding="utf-8")
    save_film(run.RESULTS / "carla.gif", films, tuple(NAMES.values()))
