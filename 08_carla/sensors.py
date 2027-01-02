"""CARLA sensors that answer once per tick, in the right-handed frame of the bridge."""
import queue
from contextlib import contextmanager

import carla
import numpy as np

METRES_PER_DEGREE = np.pi / 180.0 * 6378137.0 * 0.9996  # Sphere and map scale that CARLA 0.9.16 uses.


class Sensor:
    """Waits for the measurement of the current tick, so nothing arrives late or twice."""

    def __init__(self, car, kind, x=0.0, z=0.0, pitch=0.0, **attributes):
        blueprint = car.world.get_blueprint_library().find(f"sensor.{kind}")
        for key, value in attributes.items():
            blueprint.set_attribute(key, str(value))
        self.world, self.queue = car.world, queue.Queue()
        self.actor = car.world.spawn_actor(blueprint, carla.Transform(carla.Location(x - car.rear_offset, 0.0, z), carla.Rotation(pitch=pitch)), car.actor)
        self.actor.listen(self.queue.put)

    def read(self):
        frame = self.world.get_snapshot().frame
        while (data := self.queue.get(timeout=10.0)).frame < frame:
            pass
        return data


@contextmanager
def attached(*sensors):
    try:
        yield sensors
    finally:
        for sensor in sensors:
            sensor.actor.stop()
        sensors[0].world.tick()
        for sensor in sensors:
            sensor.actor.destroy()


def to_plane(fix, car):
    """Latitude and longitude to metres in the car's frame. CARLA's latitude grows to the RIGHT of the x axis."""
    east = fix.longitude * METRES_PER_DEGREE * np.cos(np.deg2rad(car.latitude))
    north = (fix.latitude - car.latitude) * METRES_PER_DEGREE
    return car.frame.find(east - car.longitude_metres, north)


def calibrate(car):
    """Latitude and longitude of the map origin."""
    geo = car.world.get_map().transform_to_geolocation(carla.Location(0.0, 0.0, 0.0))
    car.latitude, car.longitude_metres = geo.latitude, geo.longitude * METRES_PER_DEGREE * np.cos(np.deg2rad(geo.latitude))


def gnss(car, std=0.0, seed=0):
    calibrate(car)
    degrees = std / METRES_PER_DEGREE
    return Sensor(car, "other.gnss", noise_seed=seed, noise_lat_stddev=degrees,
                  noise_lon_stddev=degrees / np.cos(np.deg2rad(car.latitude)))


def imu(car, gyro_std=0.0, seed=0):
    return Sensor(car, "other.imu", noise_seed=seed, noise_gyro_stddev_z=gyro_std)
