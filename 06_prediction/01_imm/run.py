import pathlib
from concurrent.futures import ProcessPoolExecutor
from functools import partial

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import Car, save_gif
from imm import IMM

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
DT, NOISE, RATE, SPEED = 0.1, 0.4, 0.4, 10.0  # s, m, rad/s, m/s
QUIET, NERVOUS = 0.3, 4.0  # Process noise of the filters [m/s^2].
RUNS = 200


def track(rates):
    """True states [x, y, vx, vy] of a car at constant speed with the given yaw rate in every step."""
    yaw = np.r_[0.0, np.cumsum(rates) * DT]
    middle = (yaw[:-1] + yaw[1:]) / 2.0
    shrink = np.sinc(rates * DT / 2.0 / np.pi)  # Chord over arc of every step.
    x = np.r_[0.0, np.cumsum(SPEED * DT * shrink * np.cos(middle))]
    y = np.r_[0.0, np.cumsum(SPEED * DT * shrink * np.sin(middle))]
    return np.column_stack([x, y, SPEED * np.cos(yaw), SPEED * np.sin(yaw)]), yaw


def turn_scene():
    """Straight for 6 s, turn for 4 s, straight for 6 s."""
    return np.r_[np.zeros(60), np.full(40, RATE), np.zeros(60)]


def lane_change_scene():
    """Straight, then a 3.5 m lane change: a short turn one way and straight back."""
    half = np.sqrt(3.5 / (SPEED * 0.2))  # Each half turns at 0.2 rad/s.
    steps = round(half / DT)
    return np.r_[np.zeros(60), np.full(steps, 0.2), np.full(steps, -0.2), np.zeros(40)]


def filters(start, switch=0.02):
    P = np.diag([NOISE**2, NOISE**2, 1.0, 1.0])
    return {"quiet": IMM(start, P, [0.0], QUIET, DT, NOISE, 0.0), "nervous": IMM(start, P, [0.0], NERVOUS, DT, NOISE, 0.0),
            "imm": IMM(start, P, [0.0, RATE, -RATE], QUIET, DT, NOISE, switch)}


NAMES = {"quiet": "직진 모델, 작은 잡음", "nervous": "직진 모델, 큰 잡음", "imm": "IMM (직진, 좌회전, 우회전)"}
LABELS = {"quiet": "one model, small noise", "nervous": "one model, large noise", "imm": "IMM"}
COLORS = {"quiet": GRAY, "nervous": ORANGE, "imm": BLUE}


def run(rates, seed, switch=0.02):
    """Returns truth and, per filter, estimates, squared errors over covariance, and forecasts; plus the IMM weights."""
    truth, _ = track(rates)
    rng = np.random.default_rng(seed)
    bank = filters(truth[0] + np.r_[0.0, 0.0, rng.normal(0.0, 0.5, 2)], switch)
    out = {name: {"x": [], "nees": [], "far": {h: [] for h in (1.0, 2.0, 3.0)}} for name in bank}
    weights, readings = [], truth[1:, :2] + rng.normal(0.0, NOISE, (len(rates), 2))
    for k, z in enumerate(readings, 1):
        for name, one in bank.items():
            x, P = one.step(z)
            gap = x - truth[k]
            out[name]["x"].append(x)
            out[name]["nees"].append(gap @ np.linalg.solve(P, gap))
            for h in out[name]["far"]:
                after = k + round(h / DT)
                out[name]["far"][h].append(np.linalg.norm(one.forecast(h) - truth[after, :2]) if after < len(truth) else np.nan)
        weights.append(bank["imm"].weights.copy())
    return truth, readings, out, np.array(weights)


def lag_experiment():
    """A straight-line filter in a steady turn lags by (1 - alpha) T^2 a / beta, the alpha-beta filter's formula."""
    lines, rate = [], 0.05  # Slow turn, so that the acceleration hardly changes direction while the filter settles.
    truth, _ = track(np.full(600, rate))
    for accel_std in (0.3, 1.0, 4.0):
        one = IMM(truth[0], np.eye(4) * 0.1, [0.0], accel_std, DT, NOISE, 0.0)
        for z in truth[1:, :2]:
            one.step(z)
        index = accel_std * DT**2 / NOISE
        root = (4.0 + index - np.sqrt(8.0 * index + index**2)) / 4.0
        alpha = 1.0 - root**2
        beta = 2.0 * (2.0 - alpha) - 4.0 * np.sqrt(1.0 - alpha)
        predicted = (1.0 - alpha) * DT**2 * SPEED * rate / beta
        lines.append(f"| {accel_std:g} | {predicted:.3f} | {np.linalg.norm(one.estimate()[0][:2] - truth[-1, :2]):.3f} | {NOISE * np.sqrt(alpha):.3f} |")
    return ["| 가정한 가속도 잡음 [m/s²] | 예측: 회전 중의 쏠림 [m] | 측정 [m] | 직진 중의 흔들림 [m] |", "| ---: | ---: | ---: | ---: |", *lines]


def accuracy_experiment(pool):
    rates = turn_scene()
    runs = list(pool.map(partial(run, rates), range(RUNS), chunksize=10))
    truth = runs[0][0]
    parts = {"직진": np.r_[30:60], "회전": np.r_[65:100]}
    lines = []
    for name in NAMES:
        errors = np.array([np.linalg.norm(np.array(r[2][name]["x"])[:, :2] - truth[1:, :2], axis=1) for r in runs])
        nees = np.array([r[2][name]["nees"] for r in runs])
        lines.append(f"| {NAMES[name]} | " + " | ".join(f"{np.sqrt(np.mean(errors[:, part] ** 2)):.3f}" for part in parts.values())
                     + " | " + " | ".join(f"{nees[:, part].mean():.1f}" for part in parts.values()) + " |")
    weights = np.mean([r[3] for r in runs], axis=0)
    t = DT * np.arange(1, len(rates) + 1)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for name in NAMES:
        errors = np.array([np.linalg.norm(np.array(r[2][name]["x"])[:, :2] - truth[1:, :2], axis=1) for r in runs])
        axes[0].plot(t, np.sqrt(np.mean(errors**2, axis=0)), color=COLORS[name], label=LABELS[name])
    axes[0].axhline(NOISE * np.sqrt(2.0), color="#D1D5DB", linestyle=":", label="measurement alone")
    axes[0].set(xlabel="time [s]", ylabel="position RMSE [m]", ylim=(0, 1.6), title="One model must choose between calm and quick")
    for j, (label, color) in enumerate([("straight", GRAY), ("left turn", BLUE), ("right turn", GREEN)]):
        axes[1].plot(t, weights[:, j], color=color, label=label)
    axes[1].set(xlabel="time [s]", ylabel="probability", title="The IMM notices the turn")
    for ax in axes:
        ax.axvspan(6.0, 10.0, color=ORANGE, alpha=0.1, label="really turning")
    save(fig, "accuracy.png")
    return ["| 필터 | 직진 중 RMSE [m] | 회전 중 RMSE [m] | 직진 중 NEES | 회전 중 NEES |", "| --- | ---: | ---: | ---: | ---: |", *lines]


def notice(switch, seed):
    """Seconds from the start of the turn until the left turn is the most likely model."""
    truth, _ = track(turn_scene()[:100])
    rng = np.random.default_rng(seed)
    one = filters(truth[0], switch)["imm"]
    for k, z in enumerate(truth[1:, :2] + rng.normal(0.0, NOISE, (100, 2)), 1):
        one.step(z)
        if k > 60 and one.weights.argmax() == 1:
            return (k - 60) * DT
    return np.nan


def delay_experiment(pool):
    """Time until the left turn becomes the most likely model, against the fifth-root law."""
    lines, switches, measured, predicted = [], (0.1, 0.03, 0.01, 1e-3, 1e-4, 1e-5), [], []
    spread = NOISE**2 * 1.15  # Innovation variance per axis of the calm filter.
    for switch in switches:
        delays = list(pool.map(partial(notice, switch), range(100), chunksize=10))
        measured.append(np.mean(delays))
        predicted.append((40.0 * DT * spread * np.log(2.0 / switch) / (SPEED * RATE) ** 2) ** 0.2)
        lines.append(f"| {switch:g} | {predicted[-1]:.2f} | {measured[-1]:.2f} | {np.std(delays):.2f} |")
    fig, ax = plt.subplots(figsize=(6.5, 4))
    ax.semilogx(switches, predicted, "--", color=GRAY, label="predicted, fifth root")
    ax.semilogx(switches, measured, "o", color=BLUE, label="measured, mean of 100 runs")
    ax.set(xlabel="probability of switching per step", ylabel="delay [s]", ylim=(0, 1.6), title="Time to notice a turn of 0.4 rad/s")
    save(fig, "delay.png")
    return ["| 한 걸음에 모델이 바뀔 확률 | 예측: 알아채는 시간 [s] | 측정 평균 [s] | 표준편차 [s] |", "| ---: | ---: | ---: | ---: |", *lines]


def forecast_experiment(pool):
    """Forecast errors made in the middle of a long turn and in the first half of a lane change."""
    lines = []
    long_turn = np.r_[np.zeros(60), np.full(80, RATE)]
    for name, rates, part in [("계속 도는 차", long_turn, np.r_[75:105]), ("차선을 바꾸는 차", lane_change_scene(), np.r_[66:74])]:
        runs = [one[2] for one in pool.map(partial(run, rates), range(RUNS), chunksize=10)]
        for one in NAMES:
            far = [np.nanmean([np.array(r[one]["far"][h])[part] for r in runs]) for h in (1.0, 2.0, 3.0)]
            lines.append(f"| {name} | {NAMES[one]} | " + " | ".join(f"{value:.2f}" for value in far) + " |")
    return ["| 장면 | 필터 | 1초 뒤 [m] | 2초 뒤 [m] | 3초 뒤 [m] |", "| --- | --- | ---: | ---: | ---: |", *lines]


def animation():
    """Measurements, estimate and 2 s forecast of the IMM and of the single calm filter."""
    rates = turn_scene()
    truth, yaw = track(rates)
    rng = np.random.default_rng(3)
    bank = filters(truth[0])
    readings = truth[1:, :2] + rng.normal(0.0, NOISE, (len(rates), 2))
    history = []
    for z in readings:
        for one in bank.values():
            one.step(z)
        history.append({name: (one.estimate()[0], np.array([one.forecast(h) for h in np.linspace(0.0, 2.0, 11)]), one.weights.copy()) for name, one in bank.items()})
    fig, (road, bars) = plt.subplots(1, 2, figsize=(9, 4.4), gridspec_kw={"width_ratios": [3.4, 1]})
    road.plot(truth[:, 0], truth[:, 1], "--", color="#D1D5DB")
    car = Car(road, GREEN)
    dots, = road.plot([], [], ".", color=GRAY, markersize=5, label="measurements")
    lines = {name: road.plot([], [], color=COLORS[name], linewidth=2.5, label=f"2 s forecast, {LABELS[name]}")[0] for name in ("quiet", "imm")}
    road.set(aspect="equal", xlabel="x [m]", ylabel="y [m]")
    road.legend(loc="lower right", fontsize=8)
    columns = bars.bar(["straight", "left", "right"], [0, 0, 0], color=[GRAY, BLUE, GREEN])
    bars.set(ylim=(0, 1), title="model probability")

    def draw(k):
        car.set(truth[k + 1, 0], truth[k + 1, 1], yaw[k + 1])
        dots.set_data(*readings[max(0, k - 15):k + 1].T)
        for name, line in lines.items():
            line.set_data(*history[k][name][1].T)
        for column, weight in zip(columns, history[k]["imm"][2]):
            column.set_height(weight)
        road.set(xlim=(truth[k + 1, 0] - 20.0, truth[k + 1, 0] + 30.0), ylim=(truth[k + 1, 1] - 15.0, truth[k + 1, 1] + 25.0))
        road.set_title(f"t = {(k + 1) * DT:.1f} s, the car " + ("turns" if rates[k] else "drives straight"), loc="left", fontsize=10)

    save_gif(fig, draw, range(30, 140), RESULTS / "animation.gif", fps=8)


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    with ProcessPoolExecutor() as pool:
        accuracy, delay, forecast = accuracy_experiment(pool), delay_experiment(pool), forecast_experiment(pool)
    tables = ["## 직진 모델로 회전하는 차를 볼 때", "", *lag_experiment(), "", "## 직진 6초, 회전 4초, 직진 6초", "", *accuracy, "",
              "## 회전을 알아채는 시간", "", *delay, "", "## 단기 예측의 평균 오차", "", *forecast, ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
