"""DQN policies of a straight road on the CARLA car: does a finer choice of steering angles help? `--replot` needs no server."""
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.linalg import solve_discrete_are

ROOT = pathlib.Path(__file__).parents[3]
sys.path.insert(0, str(ROOT / "08_carla" / "05_learning"))

from adlab.lateral_model import discrete_error_model
from adlab.simulation import CONTROL_DT
from adlab.tracking_env import OBS_SCALE, Q_HEADING, Q_LATERAL, R_STEER, TrackingEnv, evaluate
from policies import CAR_NAMES, CARS, SPEED, cost, finished, forward, lqr_policy, main, read, relu, road_rms, spread_of, starts, steer_rate

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
SEEDS, LEVELS, EXACT = 5, (5, 9, 17), (5, 9, 17, 33)


def action_set(levels):
    """As in topic 05-01, whose file needs torch."""
    return np.linspace(-1.0, 1.0, levels) ** 3


def network(weights):
    actions = action_set(len(weights[-1]))
    return lambda obs: actions[forward(weights, np.asarray(obs, dtype=np.float64), relu).argmax(1)]


def exact_policy(levels, car):
    """Try every action once on the model, then count on LQR: the best that this set of actions can do, without learning."""
    a, b, _ = discrete_error_model(SPEED, car, CONTROL_DT)
    p = solve_discrete_are(a, b, np.diag([Q_LATERAL, Q_HEADING, 0.0]), np.array([[R_STEER]]))
    env, actions = TrackingEnv(1, 0, params=car), action_set(levels)

    def policy(obs):
        x, columns = np.asarray(obs) * OBS_SCALE, []
        for action in actions:
            command = action * car.max_steer
            after = env.dynamics(x, np.full(len(x), command))
            columns.append(R_STEER * command**2 + np.einsum("ij,jk,ik->i", after, p, after))
        return actions[np.argmin(columns, axis=0)]
    return policy


NETS = read(RESULTS / "policies.npz")
DQN = {n: {f"DQN_{car}_{n}_{seed}": network(NETS[f"{car}_{n}_{seed}"]) for car in CARS for seed in range(SEEDS)} for n in LEVELS}
SURE = {f"exact_{n}": exact_policy(n, CARS["new"]) for n in EXACT} | {f"LQR_{car}": lqr_policy(CARS[car]) for car in CARS}
PARTS = {}
for key, policies in [*((str(n), DQN[n]) for n in LEVELS), ("sure", SURE)]:
    PARTS[f"straight_{key}"] = "STRAIGHT", {name: (p, starts()) for name, p in policies.items()}
    PARTS[f"bend_{key}"] = "DOWNTOWN", {name: (p, None) for name, p in policies.items()}


def one_or_many(values, digits=1):
    return spread_of(values, digits) if len(values) > 1 else f"{values[0]:.{digits}f}"


def rows_of():
    """(title, names, key of the part)"""
    yield "LQR (연속), 원래 차", ["LQR_old"], "sure"
    yield "LQR (연속), CARLA 차의 모델", ["LQR_new"], "sure"
    for n in EXACT:
        yield f"가치를 정확히 앎, {n}개, CARLA 차의 모델", [f"exact_{n}"], "sure"
    for car in CARS:
        for n in LEVELS:
            yield f"DQN, {n}개, {CAR_NAMES[car]}", [f"DQN_{car}_{n}_{s}" for s in range(SEEDS)], str(n)


def report(paths, real, model):
    lines = ["# 학습한 차에서 (05장의 환경, 초기 상태 200개의 평균 비용, 마지막 정책)", "",
             "| 차 | LQR | " + " | ".join(f"DQN {n}개" for n in LEVELS) + " | " + " | ".join(f"정확한 가치 {n}개" for n in EXACT) + " |", "| --- " + "| ---: " * (1 + len(LEVELS) + len(EXACT)) + "|"]
    for car, params in CARS.items():
        cells = [f"{evaluate(lqr_policy(params), params=params):.2f}"]
        cells += [spread_of([evaluate(p, params=params) for name, p in DQN[n].items() if f"_{car}_" in name]) for n in LEVELS]
        cells += [f"{evaluate(exact_policy(n, params), params=params):.2f}" for n in EXACT]
        lines.append(f"| {CAR_NAMES[car]} | " + " | ".join(cells) + " |")
    lines += ["", f"# CARLA (직선은 같은 출발 {len(starts())}개의 5초 비용, 커브는 도심의 첫 커브의 횡오차 RMS, 모두 10 m/s, DQN은 시드 {SEEDS}개의 평균 ± 표준편차)", "",
              "| 정책 | 직선의 비용, 모델 | CARLA | 커브 [cm], 그대로, 모델 | CARLA | 커브를 알려 줌, 모델 | CARLA | 명령의 변화, 그대로 [deg/s] | 알려 줌 [deg/s] | 차로에 남은 주행 |", "| --- " + "| ---: " * 9 + "|"]
    for title, names, key in rows_of():
        straight, bend = f"straight_{key}", f"bend_{key}"
        cells = [one_or_many([np.mean([cost(d) for d in where[straight][n]]) for n in names], 1) for where in (model, real)]
        for help in ("bare", "help"):
            cells += [one_or_many([road_rms(where[bend][f"{n}/{help}"]) for n in names]) for where in (model, real)]
        cells += [one_or_many([steer_rate(real[bend][f"{n}/{help}"][2]) for n in names], 0) for help in ("bare", "help")]
        done = [finished(real[bend][f"{n}/{h}"], paths[bend]) for n in names for h in ("bare", "help")]
        lines.append(f"| {title} | " + " | ".join(cells) + f" | {sum(done)}/{len(done)} |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figure(paths, real)


def figure(paths, real):
    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    path = paths["bend_sure"]
    for ax, help, title in ((axes[0], "bare", "as learnt"), (axes[1], "help", "told about the bend")):
        for name, key, color, label in (("DQN_new_9_0", "9", BLUE, "DQN, 9 angles"), ("exact_9", "sure", ORANGE, "exact values, 9 angles"), ("LQR_new", "sure", GRAY, "LQR, any angle")):
            rows = real[f"bend_{key}"][f"{name}/{help}"]
            ax.plot(SPEED * rows[0], np.rad2deg(rows[2]), color=color, linewidth=1.2, label=label)
        ax.axvspan(path.s[np.argmax(np.abs(path.curvature) > 0.003)], 166, color="#E5E7EB", zorder=0)
        ax.set(title=f"Steering command in the bend, {title}", xlabel="distance [m]", ylabel="command [deg]", xlim=(85, 130), ylim=(-18, 18))
    for car, color, label in (("old", ORANGE, "learnt on the car of chapter 05"), ("new", BLUE, "learnt on the CARLA car")):
        costs = [[np.mean([cost(d) for d in real[f"straight_{n}"][f"DQN_{car}_{n}_{s}"]]) for s in range(SEEDS)] for n in LEVELS]
        axes[2].plot([n * (0.97 if car == "old" else 1.03) for n in LEVELS for _ in range(SEEDS)], np.ravel(costs), "o", color=color, alpha=0.7, label=f"DQN, {label}")
    axes[2].plot(EXACT, [np.mean([cost(d) for d in real["straight_sure"][f"exact_{n}"]]) for n in EXACT], "s--", color=GREEN, label="exact values")
    axes[2].axhline(np.mean([cost(d) for d in real["straight_sure"]["LQR_new"]]), color=GRAY, linestyle="--", label="LQR")
    axes[2].set(title="Cost on a straight road in CARLA (one dot per seed)", xlabel="number of steering angles", ylabel="cost over 5 s", xscale="log", yscale="log", xticks=EXACT, xticklabels=EXACT)
    axes[2].minorticks_off()
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "coarse.png", dpi=130)


if __name__ == "__main__":
    main(RESULTS, PARTS, report)
