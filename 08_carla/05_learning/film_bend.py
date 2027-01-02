"""Record the CARLA camera while two learnt policies drive the first downtown bend side by side.

python 08_carla/05_learning/film_bend.py 01_dqn|02_ppo|03_sac --port 2000
"""
import argparse
import pathlib
import sys

import carla

HERE = pathlib.Path(__file__).parent
sys.path.insert(0, str(HERE))

import policies
import town
from bridge import Vehicle
from film import EVERY, Filmed, chase_camera, draw_path, save_film
from sensors import attached
from twin import closed_loop

FIRST, LAST = 82.0, 150.0  # Piece of the road that is shown [m].
# Per topic: two drives as (part of run.py, policy, told about the bend, title).
SCENES = {
    "01_dqn": (("bend_9", "DQN_new_9_0", False, "DQN, as learnt"), ("bend_9", "DQN_new_9_0", True, "DQN, told about the bend")),
    "02_ppo": (("DOWNTOWN", "PPO_new_0", False, "PPO, as learnt"), ("DOWNTOWN", "PPO_new_0", True, "PPO, told about the bend")),
    "03_sac": (("bend_1", "SAC_new_1_0", False, "SAC, as learnt"), ("bend_1", "SAC_new_1_0", True, "SAC, told about the bend")),
}

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("topics", nargs="+", choices=list(SCENES))
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    with town.town_world(args.port, town.DOWNTOWN.town, rendering=True) as world:
        frame, path = town.lane(world, town.DOWNTOWN)
        world.set_weather(carla.WeatherParameters.ClearNoon)
        draw_path(world, path, frame)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        try:
            with attached(camera := chase_camera(car)):
                for topic in args.topics:
                    sys.path.insert(0, str(HERE / topic))
                    sys.modules.pop("run", None)
                    import run
                    films = []
                    for part, name, told, _ in SCENES[topic]:
                        filmed = Filmed(car, camera)
                        car.place(-35.0, 0.0)
                        closed_loop(filmed, policies.Driver(run.PARTS[part][1][name][0], told), path, 0.0, policies.SPEED, max_time=LAST / policies.SPEED, lost=6.0)
                        films.append(filmed.frames[round(FIRST / policies.SPEED / 0.05 / EVERY):])
                    save_film(run.RESULTS / "carla.gif", films, [scene[3] for scene in SCENES[topic]])
        finally:
            car.actor.destroy()
