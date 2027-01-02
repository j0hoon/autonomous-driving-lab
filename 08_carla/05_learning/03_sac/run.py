"""SAC policies that learnt from little or much driving, on the CARLA car. `--replot` needs no server."""
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path.insert(0, str(ROOT / "08_carla" / "05_learning"))

from adlab.simulation import CONTROL_DT
from adlab.tracking_env import evaluate
from policies import CAR_NAMES, CARS, SPEED, centred, cost, finished, forward, lqr_policy, main, read, relu, road_rms, spread_of, standing_place, starts, steer_rate

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
SEEDS, FRESH, GOAL = 5, (16, 4, 1), 15.0  # New samples per update, and the cost that counts as learnt in topic 05-03.
COLORS = {16: BLUE, 4: ORANGE, 1: GREEN}


def network(weights):
    return lambda obs: np.tanh(forward(weights, np.asarray(obs, dtype=np.float64), relu)[:, 0])


NETS = read(RESULTS / "policies.npz")
SAC = {n: {f"SAC_{car}_{n}_{seed}": network(NETS[f"{car}_{n}_{seed}"]) for car in CARS for seed in range(SEEDS)} for n in FRESH}
SURE = {f"LQR_{car}": lqr_policy(CARS[car]) for car in CARS}
MOVED = {f"{name}_centred": centred(policy) for name, policy in SAC[1].items()}
PARTS = {}
for key, policies in [*((str(n), SAC[n]) for n in FRESH), ("lqr", SURE), ("centred", MOVED)]:
    PARTS[f"straight_{key}"] = "STRAIGHT", {name: (p, starts()) for name, p in policies.items()}
    PARTS[f"bend_{key}"] = "DOWNTOWN", {name: (p, None) for name, p in policies.items()}


def one_or_many(values, digits=1):
    return spread_of(values, digits) if len(values) > 1 else f"{values[0]:.{digits}f}"


def report(paths, real, model):
    with np.load(RESULTS / "curves.npz") as file:
        curves = {k: file[k] for k in file.files}
    lines = [f"# 학습 (갱신은 모두 6000번, 시드 {SEEDS}개, 05장의 환경에서 잰 비용)", "",
             "| 차 | 갱신마다 새 표본 | 전체 주행 걸음 | 실제 시간으로 [분] | 비용 15까지의 걸음 (중앙값) | 마지막 비용 | 가운데로 옮긴 뒤 | LQR |", "| --- " + "| ---: " * 7 + "|"]
    for car, params in CARS.items():
        for n in FRESH:
            group = [curves[f"{car}_{n}_{s}"] for s in range(SEEDS)]
            moved = [evaluate(centred(SAC[n][f"SAC_{car}_{n}_{s}"]), params=params) for s in range(SEEDS)]
            reached = [next((step for step, c in curve if c < GOAL), np.inf) for curve in group]
            lines.append(f"| {CAR_NAMES[car]} | {n} | {6000 * n} | {6000 * n * CONTROL_DT / 60:.0f} | {np.median(reached):.0f} | {spread_of([curve[-1, 1] for curve in group])} | {spread_of(moved)} | {evaluate(lqr_policy(params), params=params):.2f} |")
    lines += ["", "# SAC가 직선에서 자리 잡는 곳 [cm]", "", "정책의 명령이 0이 되는 횡오차와, CARLA 직선 주행 10번의 마지막 1초를 평균한 횡오차다.", "",
              "| 차 | 새 표본 | | " + " | ".join(f"시드 {s}" for s in range(SEEDS)) + " |", "| --- | ---: | --- " + "| ---: " * SEEDS + "|"]
    for car in CARS:
        for n in FRESH:
            names, drives = [f"SAC_{car}_{n}_{s}" for s in range(SEEDS)], real[f"straight_{n}"]
            lines.append(f"| {CAR_NAMES[car]} | {n} | 명령이 0인 곳 | " + " | ".join(f"{100 * standing_place(SAC[n][name]):.1f}" for name in names) + " |")
            lines.append(f"| {CAR_NAMES[car]} | {n} | CARLA | " + " | ".join(f"{100 * drives[name][:, -20:, 0].mean():.1f}" for name in names) + " |")
    lines += ["", f"# CARLA (직선은 같은 출발 {len(starts())}개의 5초 비용, 커브는 도심의 첫 커브의 횡오차 RMS, 모두 10 m/s)", "",
              "| 정책 | 직선의 비용, 모델 | CARLA | 커브 [cm], 그대로, 모델 | CARLA | 커브를 알려 줌, 모델 | CARLA | 명령의 변화, 알려 줌 [deg/s] | 차로에 남은 주행 |", "| --- " + "| ---: " * 8 + "|"]
    rows = [(f"LQR, {CAR_NAMES[car]}", [f"LQR_{car}"], "lqr") for car in CARS]
    rows += [(f"SAC, 새 표본 {n}개, {CAR_NAMES[car]}", [f"SAC_{car}_{n}_{s}" for s in range(SEEDS)], str(n)) for car in CARS for n in FRESH]
    rows += [(f"SAC, 새 표본 1개, 가운데로 옮김, {CAR_NAMES[car]}", [f"SAC_{car}_1_{s}_centred" for s in range(SEEDS)], "centred") for car in CARS]
    for title, names, key in rows:
        straight, bend = f"straight_{key}", f"bend_{key}"
        cells = [one_or_many([np.mean([cost(d) for d in where[straight][n]]) for n in names]) for where in (model, real)]
        for help in ("bare", "help"):
            cells += [one_or_many([road_rms(where[bend][f"{n}/{help}"]) for n in names]) for where in (model, real)]
        cells.append(one_or_many([steer_rate(real[bend][f"{n}/help"][2]) for n in names], 0))
        done = [finished(real[bend][f"{n}/{h}"], paths[bend]) for n in names for h in ("bare", "help")]
        lines.append(f"| {title} | " + " | ".join(cells) + f" | {sum(done)}/{len(done)} |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figure(paths, real, curves)


def figure(paths, real, curves):
    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    for n in FRESH:
        group = np.array([curves[f"new_{n}_{s}"] for s in range(SEEDS)])
        axes[0].loglog(group[0, :, 0], np.median(group[:, :, 1], axis=0), color=COLORS[n], label=f"{n} new samples per update")
        for car, marker in (("old", "x"), ("new", "o")):
            costs = [np.mean([cost(d) for d in real[f"straight_{n}"][f"SAC_{car}_{n}_{s}"]]) for s in range(SEEDS)]
            axes[1].plot([6000 * n * (0.93 if car == "old" else 1.07)] * SEEDS, costs, marker, color=COLORS[n], label="learnt on the car of chapter 05" if (n, car) == (16, "old") else "learnt on the CARLA car" if (n, car) == (16, "new") else None)
    axes[0].set(title="Learning on the CARLA car's model, median of 5 seeds", xlabel="environment steps", ylabel="cost over 5 s")
    axes[1].axhline(np.mean([cost(d) for d in real["straight_lqr"]["LQR_new"]]), color=GRAY, linestyle="--", label="LQR")
    axes[1].set(title="Driving in CARLA, straight road (one mark per seed)", xlabel="steps driven while learning", ylabel="cost over 5 s", xscale="log")
    path = paths["bend_1"]
    axes[2].fill_between(path.s, -90, 30, where=np.abs(path.curvature) > 0.003, color="#E5E7EB")
    for part, kind, color, label in (("bend_1", "/bare", RED, "as learnt"), ("bend_1", "/help", ORANGE, "told about the bend"), ("bend_centred", "_centred/help", GREEN, "told, and moved to the centre")):
        for s in range(SEEDS):
            rows = real[part][f"SAC_new_1_{s}{kind}"]
            axes[2].plot(SPEED * rows[0], 100 * rows[1], color=color, alpha=0.7, label=label if s == 0 else None)
    axes[2].set(title="First downtown bend, SAC after 6000 steps", xlabel="distance [m]", ylabel="lateral error [cm]", xlim=(70, 205), ylim=(-90, 30))
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "reuse.png", dpi=130)


if __name__ == "__main__":
    main(RESULTS, PARTS, report)
