"""Train the policies of topics 05-01 to 05-03 for two cars and keep them in each topic's results/policies.npz. Needs torch, no CARLA.

python 08_carla/05_learning/learn.py dqn|ppo|sac
"""
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

HERE = pathlib.Path(__file__).parent
TOPICS = {"dqn": "01_dqn", "ppo": "02_ppo", "sac": "03_sac"}
sys.path[:0] = [str(HERE), *(str(HERE.parents[1] / "05_learning" / t) for t in TOPICS.values())]

SEEDS, DQN_LEVELS, SAC_CARS, SAC_UPDATES = 5, (5, 9, 17), (16, 4, 1), 6000


def job(task):
    """(name, weights, learning curve) of one training."""
    import numpy as np
    import torch
    from policies import CARS, layers, learn_with
    torch.set_num_threads(1)
    method, car, option, seed = task
    nets = []
    watch = lambda steps, net: nets.append(net)
    if method == "dqn":
        import dqn
        curve = learn_with(dqn, CARS[car])(seed, levels=option, watch=watch)[0]
    elif method == "sac":
        import sac
        curve = learn_with(sac, CARS[car])(seed, steps=SAC_UPDATES * option, envs=option, every=250 * option, watch=watch)[0]
    else:
        import ppo
        params = CARS[car] if option == "limited" else replace(CARS[car], max_steer_rate=1e9)
        curve = ppo.train(seed, params=params, watch=watch)[0]
    return f"{car}_{option}_{seed}", layers(nets[-1]), np.array(curve, dtype=np.float32)


if __name__ == "__main__":
    import numpy as np
    from policies import save
    method = sys.argv[1]
    options = {"dqn": DQN_LEVELS, "ppo": ("limited", "free"), "sac": SAC_CARS}[method]
    tasks = [(method, car, option, seed) for option in options for car in ("old", "new") for seed in range(SEEDS)]
    with ProcessPoolExecutor(5) as pool:
        outcomes = []
        for name, weights, curve in pool.map(job, tasks):
            outcomes.append((name, weights, curve))
            print(name, [round(float(c), 1) for c in curve[-3:, 1]], flush=True)
    results = HERE / TOPICS[method] / "results"
    results.mkdir(exist_ok=True)
    save(results / "policies.npz", {name: weights for name, weights, _ in outcomes})
    np.savez_compressed(results / "curves.npz", **{name: curve for name, _, curve in outcomes})
