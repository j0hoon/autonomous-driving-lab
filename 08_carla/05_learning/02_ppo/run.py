"""PPO policies of a straight road on the CARLA car, next to LQR and MPC with the same cost. `--replot` needs no server."""
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla" / "05_learning"), str(ROOT / "02_control" / "05_mpc"), str(ROOT / "02_control" / "04_lqr")]

from adlab.path import straight
from adlab.tracking_env import OBS_SCALE, Q_HEADING, Q_LATERAL, R_STEER, evaluate
from adlab.vehicle import State
from lqr import LQR
from mpc import MPC
from policies import CAR_NAMES, CARS, SPEED, centred, cost, finished, forward, lqr_policy, main, read, road_rms, spread_of, starts, steer_rate
from twin import TwinParams

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
SEEDS, SPREADS = 5, {"straight": 1.0, "small": 0.1}
ROADS = {"DOWNTOWN": "도심", "HIGHWAY": "고속도로"}


def network(weights):
    return lambda obs: forward(weights, np.asarray(obs, dtype=np.float64), np.tanh)[:, 0]


def mpc_policy(car, horizon=60):
    """MPC with the same cost and the steering limits, as in topic 05-02."""
    mpc, path = MPC(car, SPEED, Q_LATERAL, Q_HEADING, R_STEER, horizon), straight()
    return lambda obs: np.array([mpc(State(x=50.0, y=x[0], yaw=x[1], v=SPEED, steer=x[2]), path)[1] / car.max_steer for x in obs * OBS_SCALE])


NETS = read(RESULTS / "policies.npz")
POLICIES = {f"PPO_{car}_{seed}": network(NETS[f"{car}_limited_{seed}"]) for car in CARS for seed in range(SEEDS)}
POLICIES |= {f"LQR_{car}": lqr_policy(CARS[car]) for car in CARS} | {"MPC_new": mpc_policy(CARS["new"])}
PARTS = {part: ("STRAIGHT", {name: (p, starts(spread)) for name, p in POLICIES.items()}) for part, spread in SPREADS.items()}
PARTS |= {road: (road, {name: (p, None) for name, p in POLICIES.items()}) for road in ROADS}


def group(kind, car):
    return [f"{kind}_{car}_{s}" for s in range(SEEDS)] if kind == "PPO" else [f"{kind}_{car}"]


ROWS = [("LQR", "old"), ("PPO", "old"), ("LQR", "new"), ("MPC", "new"), ("PPO", "new")]
TITLES = {("LQR", "old"): "LQR, 원래 차", ("PPO", "old"): "PPO, 원래 차", ("LQR", "new"): "LQR, CARLA 차의 모델", ("MPC", "new"): "MPC, CARLA 차의 모델", ("PPO", "new"): "PPO, CARLA 차의 모델"}


def one_or_many(values, digits=1):
    return spread_of(values, digits) if len(values) > 1 else f"{values[0]:.{digits}f}"


def environment_cost(job):
    """Cost in the environment of chapter 05, divided by the square of the spread. `kind` is LQR, MPC, the seed of a PPO policy, or (seed,) for that policy moved to the centre line."""
    car, option, spread, kind = job
    params = CARS[car] if option == "limited" else replace(CARS[car], max_steer_rate=1e9)
    if isinstance(kind, str):
        policy = {"LQR": lqr_policy, "MPC": mpc_policy}[kind](params)
    else:
        policy = centred(network(NETS[f"{car}_{option}_{kind[0]}"])) if isinstance(kind, tuple) else network(NETS[f"{car}_{option}_{kind}"])
    return evaluate(policy, params=params, spread=spread) / spread**2


def report(paths, real, model):
    lines = ["# 학습한 차에서 (05장의 환경, 초기 상태 200개)", "", "비용은 초기 오차 배율의 제곱으로 나눴다. PPO는 시드 5개의 평균 ± 표준편차다.", "",
             "| 차 | 바퀴 속도 제한 | 초기 오차 배율 | LQR | MPC | PPO | LQR을 이긴 시드 | 가운데로 옮긴 PPO |", "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    cases = [(car, option, spread) for car in CARS for option in ("limited", "free") for spread in (1.0, 0.1)]
    kinds = ("LQR", "MPC", *range(SEEDS), *((s,) for s in range(SEEDS)))
    with ProcessPoolExecutor(5) as pool:
        costs = iter(list(pool.map(environment_cost, [(*case, kind) for case in cases for kind in kinds])))
    for car, option, spread in cases:
        lqr, mpc, *ppo = (next(costs) for _ in kinds)
        ppo, moved = ppo[:SEEDS], ppo[SEEDS:]
        label = f"{np.rad2deg(CARS[car].max_steer_rate):.0f} deg/s" if option == "limited" else "없음"
        lines.append(f"| {CAR_NAMES[car]} | {label} | {spread:g} | {lqr:.2f} | {mpc:.2f} | {spread_of(ppo, 2)} | {np.sum(np.array(ppo) < lqr)}/{SEEDS} | {spread_of(moved, 2)} |")
    lines += ["", f"# CARLA의 직선 (같은 출발 {len(starts())}개, 5초 동안의 비용 / 배율의 제곱)", "",
              "| 정책, 배운 차 | 배율 1, 모델 | CARLA | 배율 0.1, 모델 | CARLA |", "| --- " + "| ---: " * 4 + "|"]
    for row in ROWS:
        cells = []
        for part, spread in SPREADS.items():
            for drives in (model[part], real[part]):
                cells.append(one_or_many([np.mean([cost(d) for d in drives[name]]) / spread**2 for name in group(*row)], 2))
        lines.append(f"| {TITLES[row]} | " + " | ".join(cells) + " |")
    lines += ["", "# PPO가 직선에서 자리 잡는 곳 [cm]", "", "정책의 명령이 0이 되는 횡오차와, 배율 1로 출발한 CARLA 주행 10번의 마지막 1초를 평균한 횡오차다.", "",
              "| 배운 차 | | " + " | ".join(f"시드 {s}" for s in range(SEEDS)) + " |", "| --- | --- " + "| ---: " * SEEDS + "|"]
    offsets = np.linspace(-0.3, 0.3, 601)
    still = np.column_stack([offsets, np.zeros((601, 2))]) / OBS_SCALE
    for car in CARS:
        names = group("PPO", car)
        lines.append(f"| {CAR_NAMES[car]} | 명령이 0인 곳 | " + " | ".join(f"{100 * offsets[np.argmin(np.abs(POLICIES[n](still)))]:.1f}" for n in names) + " |")
        lines.append(f"| {CAR_NAMES[car]} | CARLA | " + " | ".join(f"{100 * real['straight'][n][:, -20:, 0].mean():.1f}" for n in names) + " |")
    for road, title in ROADS.items():
        path, drives = paths[road], real[road]
        lines += ["", f"# {title}의 첫 커브 (10 m/s, 횡오차 RMS [cm])", "",
                  "| 정책, 배운 차 | 그대로, 모델 | CARLA | 커브를 알려 줌, 모델 | CARLA | 명령의 변화 [deg/s], CARLA | 차로에 남은 주행 |", "| --- " + "| ---: " * 6 + "|"]
        for row in ROWS:
            names, cells = group(*row), []
            for help in ("bare", "help"):
                cells += [one_or_many([road_rms(where[f"{n}/{help}"]) for n in names]) for where in (model[road], drives)]
            cells.append(one_or_many([steer_rate(drives[f"{n}/help"][2]) for n in names]))
            done = [finished(drives[f"{n}/{h}"], path) for n in names for h in ("bare", "help")]
            lines.append(f"| {TITLES[row]} | " + " | ".join(cells) + f" | {sum(done)}/{len(done)} |")
    path, drives = paths["DOWNTOWN"], real["DOWNTOWN"]
    bend = np.flatnonzero(np.abs(path.curvature) > 0.7 * np.abs(path.curvature).max())
    last = bend[-len(bend) // 4:]
    curvature, part = path.curvature[last].mean(), slice(*(round(path.s[i] / SPEED / 0.05) for i in (last[0], last[-1])))
    lines += ["", f"# 도심 커브의 끝쪽(반지름 {1 / curvature:.0f} m)에서 자리 잡는 횡오차 [cm]", "", "| 정책, 배운 차 | 그대로, 식 (LQR) | 그대로, CARLA | 커브를 알려 줌, CARLA |", "| --- " + "| ---: " * 3 + "|"]
    for kind, car in ROWS:
        k1, k2, k3 = LQR(CARS[car], SPEED, Q_LATERAL, Q_HEADING, R_STEER).gain
        needed = -100.0 * ((1.0 + k3) * np.arctan(TwinParams.wheelbase * curvature) + k2 * TwinParams().slip(curvature, SPEED)) / k1
        cells = [one_or_many([100.0 * drives[f"{n}/{h}"][1, part].mean() for n in group(kind, car)]) for h in ("bare", "help")]
        lines.append(f"| {TITLES[kind, car]} | {needed:.1f} | " + " | ".join(cells) + " |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figure(paths, real)


def figure(paths, real):
    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    offsets = np.column_stack([np.linspace(-1.5, 1.5, 121), np.zeros((121, 2))])
    for car, color in (("old", ORANGE), ("new", BLUE)):
        for s in range(SEEDS):
            axes[0].plot(offsets[:, 0], 35.0 * np.clip(POLICIES[f"PPO_{car}_{s}"](offsets / OBS_SCALE), -1, 1), color=color, alpha=0.6, label=f"PPO, {'car of chapter 05' if car == 'old' else 'CARLA car'}" if s == 0 else None)
    axes[0].plot(offsets[:, 0], 35.0 * POLICIES["LQR_new"](offsets / OBS_SCALE), "--", color=GRAY, label="LQR, CARLA car")
    axes[0].set(title="What was learnt", xlabel="lateral error [m]", ylabel="steering command [deg]")
    t = 0.05 * np.arange(100)
    start = int(np.argmax([abs(s[0]) for s in starts()]))
    for name, color, label in (("PPO_old_0", ORANGE, "PPO, car of chapter 05"), ("PPO_new_0", BLUE, "PPO, CARLA car"), ("LQR_new", GRAY, "LQR, CARLA car")):
        axes[1].plot(t, real["straight"][name][start][:, 0], color=color, label=label)
    axes[1].set(title="CARLA, straight road", xlabel="time [s]", ylabel="lateral error [m]")
    path, drives = paths["DOWNTOWN"], real["DOWNTOWN"]
    axes[2].fill_between(path.s, -60, 30, where=np.abs(path.curvature) > 0.003, color="#E5E7EB")
    for help, color, label in (("bare", RED, "as learnt"), ("help", BLUE, "told about the bend")):
        for s in range(SEEDS):
            rows = drives[f"PPO_new_{s}/{help}"]
            axes[2].plot(SPEED * rows[0], 100 * rows[1], color=color, alpha=0.7, label=label if s == 0 else None)
    axes[2].set(title="CARLA, first downtown bend, PPO (CARLA car)", xlabel="distance [m]", ylabel="lateral error [cm]", xlim=(70, 205), ylim=(-60, 30))
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "transfer.png", dpi=130)


if __name__ == "__main__":
    main(RESULTS, PARTS, report)
