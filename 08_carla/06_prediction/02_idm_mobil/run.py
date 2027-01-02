"""IDM and MOBIL of topic 06-02 on CARLA cars. `--replot` needs only results/*.npz, no server."""
import argparse
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).parent))

from model import (ACCELS, CHANGE_TIME, DIP_CARS, DIP_SECONDS, DT, EVERY, FOLLOWERS, LANE_CARS, LANE_SECONDS, LENGTH, PERIODS, RING_ACCELS, RING_CARS,
                   RING_SECONDS, RULES, SEEDS, SETTLE, SLOW, WANTED, WARM, WAVE_SPEEDS, WINDOW, Driver, critical, dip_speed, even_speed, follow, gain,
                   lead_speed, ring)

import mobil
from adlab.animation import save_gif
from idm import critical_accel
from longitudinal import DELAYS
from mobil import Changing, RingRoad

mobil.CAR_LENGTH = LENGTH
RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
ORIGINAL_GAIN = {10.0: 0.636, 20.0: 0.946, 30.0: 1.031, 45.0: 1.043, 90.0: 1.019}  # Measured in 06_prediction/02_idm_mobil.
ORIGINAL_CRITICAL = {5.0: 1.41, 10.0: 1.35, 15.0: 1.14}
ORIGINAL_DIP = {1: 1.00, 5: 1.03, 10: 1.11, 20: 1.31}
ORIGINAL_RING = {0.6: ("4.43", "2.58"), 2.5: ("4.43", "4.43")}
ORIGINAL_LANES = {"none": ("17.89", "0"), "p0": ("19.56", "98"), "p02": ("19.53", "62"), "p1": ("22.20", "80"), "p0_b9": ("20.22", "201")}
RULE_NAMES = {"none": "차선 변경 없음", "p0": "p = 0", "p02": "p = 0.2", "p1": "p = 1", "p0_b9": "p = 0, 안전 조건 9"}
MODEL_SEEDS = range(20)


UNITS = np.array([0.001, 0.001, 0.01, 0.001])[:, None]  # Of the place, speed, place beside the lane and request kept from a lane drive.


def save(part, data):
    """Lane drives are long: keep what the table needs as whole numbers, each as its change since the step before, which compresses well."""
    data = {key: np.asarray(x, np.float32) if key != "rows" or x.ndim < 3 else x for key, x in data.items()}
    if data.get("rows", np.zeros(0)).ndim == 3:
        whole = np.rint(data.pop("rows")[:, :4].astype(float) / UNITS).astype(np.int32)
        data |= {"first": whole[0], "steps": np.diff(whole, axis=0).transpose(1, 2, 0)}
        assert (np.r_[whole[:1], data["steps"].transpose(2, 0, 1)].cumsum(axis=0) == whole).all()
    np.savez_compressed(RESULTS / f"{part}.npz", **data)


def load(part):
    with np.load(RESULTS / f"{part}.npz") as file:
        data = dict(file)
    if "steps" in data:
        data["rows"] = np.r_[data.pop("first")[None], data.pop("steps").transpose(2, 0, 1)].cumsum(axis=0) * UNITS
    return {key: x.astype(float) for key, x in data.items()}


def oscillation(v):
    """Complex amplitude of every period in the last WINDOW seconds of speeds [time, ...]."""
    last = v[-round(WINDOW / DT):]
    t = DT * np.arange(len(last))
    basis = np.column_stack([np.ones(len(t)), *(f(2.0 * np.pi * t / T) for T in PERIODS for f in (np.cos, np.sin))])
    parts = np.linalg.lstsq(basis, last.reshape(len(t), -1), rcond=None)[0]
    return (parts[1::2] - 1j * parts[2::2]).reshape(len(PERIODS), *v.shape[1:])


def per_car(size):
    """Mean gain of one car, from the leader to the last follower."""
    return (np.abs(size[..., -1]) / np.abs(size[..., 0])) ** (1.0 / FOLLOWERS)


def crossing(gains):
    """The parameter a at which the gain passes 1, on a straight line between the two nearest drives; None when it never does."""
    for (a, above), (b, below) in zip(zip(ACCELS, gains), zip(ACCELS[1:], gains[1:])):
        if above >= 1.0 > below:
            return a + (above - 1.0) / (above - below) * (b - a)
    return None


def waves():
    """Gains per car [speed][period, a]: raw, with the road's own effect taken away, and of the model; and the largest effect of the road."""
    out = {}
    for v in WAVE_SPEEDS:
        real, still = (oscillation(load(f"{kind}_{v:g}")["v"]) for kind in ("waves", "still"))
        lead = np.array([lead_speed(t, v)[0] for t in DT * np.arange(round((WARM + WINDOW) / DT) + 1)])
        model = np.stack([per_car(oscillation(follow(lead, FOLLOWERS, Driver(accel=a)))) for a in ACCELS], axis=1)
        out[v] = per_car(real), per_car(real - still), model, np.abs(still).max(axis=(1, 2))
    return out


def model_lanes(job):
    """Topic 06-02's own road with the speeds, lengths and number of cars of the CARLA drive."""
    rule, seed, length = job
    politeness, safe, allowed = RULES[rule]
    wanted = np.where(np.random.default_rng(seed).permutation(LANE_CARS) < LANE_CARS // 4, SLOW, WANTED)
    road = RingRoad(length, np.arange(LANE_CARS) * length / LANE_CARS, np.arange(LANE_CARS) % 2, np.full(LANE_CARS, 6.0), wanted,
                    Changing(politeness, 0.2 if allowed else np.inf, safe), Driver(accel=1.5))
    speeds = []
    for k in range(round(LANE_SECONDS / 0.25)):
        road.step(0.25)
        if k * 0.25 >= SETTLE:
            speeds.append(road.v.mean())
    return np.mean(speeds), road.changes, max(road.forced, default=0.0)


def lane_numbers(data):
    """Mean speed, changes, strongest braking a change was planned to force, strongest request, and the smallest bumper gap between bodies side by side less than 2 m apart."""
    rows, length = data["rows"], float(data["length"])
    s, v, beside, accel = (rows[:, i] for i in range(4))
    ahead = (s[:, None, :] - s[:, :, None]) % length
    near = np.abs(beside[:, None, :] - beside[:, :, None]) < 2.0
    gap = np.where(near & ~np.eye(s.shape[1], dtype=bool), np.minimum(ahead, length - ahead) - LENGTH, np.inf)
    return v[round(SETTLE / DT):].mean(), float(data["changes"]), data["forced"].max() if data["forced"].size else 0.0, -accel.min(), gap.min()


def report(pool):
    wave = waves()
    lines = ["# 흔들림의 배율 (10 m/s, a = 0.6 m/s²)", "", "| 주기 [s] | 원래 실험 | 예측: 지연 없음 | 예측: 식 (1), 지연 0.107초 | 모델 | CARLA 그대로 | CARLA, 도로의 영향을 뺌 |", "| ---: " * 7 + "|"]
    raw, clean, model, _ = wave[10.0]
    p, delay = Driver(accel=0.6), float(np.interp(10.0, *DELAYS))
    for i, T in enumerate(PERIODS):
        omega = 2.0 * np.pi / T
        lines.append(f"| {T:g} | {ORIGINAL_GAIN[T]:.3f} | {gain(10.0, omega, p):.3f} | {gain(10.0, omega, p, delay):.3f} | {model[i, 0]:.3f} | {raw[i, 0]:.3f} | {clean[i, 0]:.3f} |")
    for v, (raw, clean, model, road) in wave.items():
        lines += ["", f"## {v:g} m/s: 모든 a에서의 배율 (예측: 식 (1) / CARLA, 도로의 영향을 뺌)", "", "| 주기 [s] | " + " | ".join(f"a = {a:g}" for a in ACCELS) + " | 도로가 만든 흔들림 [m/s] |", "| ---: " * (len(ACCELS) + 2) + "|"]
        delay = float(np.interp(v, *DELAYS))
        for i, T in enumerate(PERIODS):
            lines.append(f"| {T:g} | " + " | ".join(f"{gain(v, 2.0 * np.pi / T, Driver(accel=a), delay):.3f} / {clean[i, j]:.3f}" for j, a in enumerate(ACCELS)) + f" | {road[i]:.3f} |")
    lines += ["", "# 안정해지는 a [m/s²]", "", "| 속도 [m/s] | 주기 [s] | 원래 실험 (긴 파장) | 식 (7), 긴 파장 | 예측: 지연 없음 | 예측: 식 (1), 지연 | 지연 1초라면 | CARLA |", "| ---: " * 8 + "|"]
    for v, (_, clean, _, _) in wave.items():
        delay = float(np.interp(v, *DELAYS))
        for i, T in ((3, 45.0), (4, 90.0)):
            omega, found = 2.0 * np.pi / T, crossing(clean[i])
            lines.append(f"| {v:g} | {T:g} | {ORIGINAL_CRITICAL[v]:.2f} | {critical_accel(v):.2f} | {critical(v, omega, 0.0):.2f} | {critical(v, omega, delay):.2f} | {critical(v, omega, 1.0):.2f} | " + ("-" if found is None else f"{found:.2f}") + " |")

    lead = np.array([dip_speed(t, 10.0)[0] for t in DT * np.arange(round(DIP_SECONDS / DT) + 1)])
    still = load("dip_still")["v"]
    line, plain, delayed = load("dip")["v"], follow(lead, DIP_CARS, Driver(accel=0.6), real=False), follow(lead, DIP_CARS, Driver(accel=0.6))
    lines += ["", "# 앞차가 1 m/s 늦췄다가 돌아올 때 속도가 떨어진 폭 [m/s]", "", "| 몇 번째 차 | 원래 실험 | 예측: 지연 없음 | 예측: 모델 | CARLA 그대로 | 앞차가 늦추지 않을 때 | 두 주행의 차이 |", "| ---: " * 7 + "|"]
    for car in (1, 5, 10, 20, 30):
        lines.append(f"| {car} | " + (f"{ORIGINAL_DIP[car]:.2f}" if car in ORIGINAL_DIP else "-") + " | " + " | ".join(f"{10.0 - speeds[:, car].min():.2f}" for speeds in (plain, delayed, line, still)) + f" | {(still - line)[:, car].max():.2f} |")

    lines += ["", f"# 원형 교차로에 {RING_CARS}대", "", "| 경우 | 원래 실험: 고르게 / 실제 평균 [m/s] | 고르게 달릴 때 [m/s] | 예측: 평균 [m/s] | CARLA: 평균 [m/s] | 예측: 마지막 100초의 속도 범위 [m/s] | CARLA | 예측: 정체가 움직이는 속도 [m/s] | CARLA |", "| --- " + "| ---: " * 8 + "|"]
    rings = {}
    for name, part, a in [("a = 0.6, 페달 표 그대로", "ring_map", 0.6), *((f"a = {a:g}, 페달 표를 고침", f"ring_{a:g}", a) for a in RING_ACCELS)]:
        data = load(part)
        length = float(data["length"])
        lost = {"missing": load("cruise")["rows"][:, :2].T} if part == "ring_map" else {}
        guess = [x[EVERY - 1::EVERY] for x in ring(RING_CARS, length, RING_SECONDS, Driver(accel=a), **lost)]
        rings[part] = data, guess, length
        late = round(100.0 / DT / EVERY)
        cells = []
        for s, v in (guess, (data["s"], data["v"])):
            last, wave_speed = v[-late:], "-"
            if last.std() > 0.1:
                jam = np.unwrap(s[-late:][np.arange(late), last.argmin(axis=1)] % length, period=length)
                wave_speed = f"{np.polyfit(DT * EVERY * np.arange(late), jam, 1)[0]:.1f}"
            cells.append((f"{last.mean():.2f}", f"{last.min():.2f} ~ {last.max():.2f}", wave_speed))
        lines.append(f"| {name} | {' / '.join(ORIGINAL_RING[a])} | {even_speed(length / RING_CARS - LENGTH, Driver(accel=a)):.2f} | " + " | ".join(f"{x} | {y}" for x, y in zip(*cells)) + " |")

    lines += ["", "# 페달 표의 오차: 속도를 유지하려면 더 부탁해야 하는 가속도 [m/s²]", "", "| 속도 [m/s] | 더 부탁해야 하는 가속도 | 0.3을 더 부탁하면 나오는 가속도 | 0.3을 덜 부탁하면 |", "| ---: " * 4 + "|"]
    lines += [f"| {v:g} | {hold:.3f} | {more:.3f} | {less:.3f} |" for v, hold, more, less in load("cruise")["rows"]]

    length = float(load("lanes_p0_0")["length"])
    answers = iter(pool.map(model_lanes, [(rule, seed, length) for rule in RULES for seed in MODEL_SEEDS], chunksize=2))
    lines += ["", f"# 차선 변경 (두 차로에 {LANE_CARS}대, 4분의 1은 느린 차. CARLA는 배치 {len(SEEDS)}가지, 모델은 {len(MODEL_SEEDS)}가지. ±는 평균의 표준오차)", "",
              "| 규칙 | 원래 실험: 속도 / 횟수 | 예측: 평균 속도 [m/s] | CARLA [m/s] | 예측: 횟수 | CARLA | 바꾸는 순간 계산한 뒤차의 최대 감속, CARLA [m/s²] | 전체의 최대 감속 요구 [m/s²] | 옆으로 겹친 차 사이의 최소 간격 [m] |", "| --- " + "| ---: " * 8 + "|"]
    spread = lambda x: f"{np.mean(x):.2f} ± {np.std(x, ddof=1) / np.sqrt(len(x)):.2f}"
    each = ["", "## 배치마다: 평균 속도 [m/s] / 횟수", "", "| 규칙 | " + " | ".join(f"CARLA, 배치 {seed}" for seed in SEEDS) + " | 9.5 m/s를 넘은 배치: 모델 | CARLA |", "| --- " + "| ---: " * (len(SEEDS) + 2) + "|"]
    for rule in RULES:
        guess = np.array([next(answers) for _ in MODEL_SEEDS])
        for name, part in [(RULE_NAMES[rule], f"lanes_{rule}")] + ([("p = 0, 한순간에 옮긴다고 보면", "instant_p0")] if rule == "p0" else []):
            runs = np.array([lane_numbers(load(f"{part}_{seed}")) for seed in SEEDS])
            lines.append(f"| {name} | {' / '.join(ORIGINAL_LANES[rule])} | {spread(guess[:, 0])} | {spread(runs[:, 0])} | {guess[:, 1].mean():.0f} | {runs[:, 1].mean():.0f} | "
                         + (f"{runs[:, 2].max():.2f}" if rule != "none" else "-") + f" | {runs[:, 3].max():.2f} | {runs[:, 4].min():.2f} |")
            each.append(f"| {name} | " + " | ".join(f"{one[0]:.2f} / {one[1]:.0f}" for one in runs) + f" | {(guess[:, 0] > 9.5).sum()} / {len(guess)} | {(runs[:, 0] > 9.5).sum()} / {len(runs)} |")
    lines += each
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(wave, line, rings)
    animation(rings["ring_0.6"], rings["ring_2.5"])


def figures(wave, line, rings):
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.2))
    T = np.linspace(8.0, 100.0, 300)
    for j, color in ((0, BLUE), (2, GREEN)):
        p = Driver(accel=ACCELS[j])
        axes[0].plot(T, gain(10.0, 2.0 * np.pi / T, p), ":", color=color, label=f"no delay, a = {ACCELS[j]:g}")
        axes[0].plot(T, gain(10.0, 2.0 * np.pi / T, p, 0.107), color=color, label=f"delay 0.107 s, a = {ACCELS[j]:g}")
        axes[0].plot(PERIODS, wave[10.0][1][:, j], "o", color=color, label=f"CARLA, a = {ACCELS[j]:g}")
    axes[0].plot(T, gain(10.0, 2.0 * np.pi / T, Driver(accel=0.6), 1.0), "--", color=GRAY, label="delay 1 s, a = 0.6")
    axes[0].axhline(1.0, color=RED, linewidth=1)
    axes[0].set(xlabel="period of the oscillation [s]", ylabel="gain per car", title="One car makes it how much larger?")
    v = np.linspace(2.0, 18.0, 80)
    axes[1].plot(v, [critical_accel(x) for x in v], color=GRAY, label="eq. (7), endless waves")
    for i, period, color in ((3, 45.0, ORANGE), (4, 90.0, BLUE)):
        axes[1].plot(v, [critical(x, 2.0 * np.pi / period, float(np.interp(x, *DELAYS))) for x in v], color=color, label=f"predicted, period {period:g} s")
        found = [(speed, a) for speed in WAVE_SPEEDS if (a := crossing(wave[speed][1][i])) is not None]
        if found:
            axes[1].plot(*zip(*found), "o", color=color, label=f"CARLA, period {period:g} s")
    axes[1].set(xlabel="speed [m/s]", ylabel="a at which waves stop growing [m/s²]", ylim=(0, 2), title="How brisk must drivers be?")
    t = DT * np.arange(len(line))
    for car, color in ((0, "#111827"), (1, "#93C5FD"), (10, BLUE), (20, ORANGE), (30, RED)):
        axes[2].plot(t, line[:, car], color=color, label=f"car {car}" if car else "leader")
    axes[2].set(xlabel="time [s]", ylabel="speed [m/s]", title="A 1 m/s dip runs along 30 CARLA cars")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "waves.png", dpi=130)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2), sharey=True, layout="constrained")
    for ax, part, title in zip(axes, ("ring_0.6", "ring_2.5", "ring_map"), ("a = 0.6: a jam from nothing", "a = 2.5: the nudge fades", "a = 0.6 with the raw pedal map: no jam")):
        data, _, length = rings[part]
        t = DT * EVERY * np.arange(len(data["v"]))
        keep = slice(0, None, 2)
        picture = ax.scatter(np.repeat(t[keep], RING_CARS), (data["s"][keep] % length).ravel(), c=data["v"][keep].ravel(), s=2, cmap="RdYlBu", vmin=0, vmax=7)
        ax.set(xlabel="time [s]", title=title)
    axes[0].set_ylabel("position in the roundabout [m]")
    fig.colorbar(picture, ax=axes, label="speed [m/s]")
    fig.savefig(RESULTS / "ring.png", dpi=130)
    plt.close(fig)


def animation(hesitant, brisk):
    """Both roundabouts from above, as recorded in CARLA."""
    fig, axes = plt.subplots(1, 2, figsize=(7.6, 4.2))
    artists, radius = [], hesitant[2] / (2.0 * np.pi)
    for ax, (data, _, length), name in zip(axes, (hesitant, brisk), ("a = 0.6", "a = 2.5")):
        ax.add_patch(plt.Circle((0, 0), radius, fill=False, color="#E5E7EB", linewidth=14))
        ax.set(xlim=(-30, 30), ylim=(-30, 30), aspect="equal", xticks=[], yticks=[])
        artists.append((ax, name, data, length, ax.scatter(np.zeros(RING_CARS), np.zeros(RING_CARS), c=np.zeros(RING_CARS), cmap="RdYlBu", vmin=0, vmax=7, s=110, edgecolors="#111827", linewidths=0.6, zorder=5)))

    def draw(k):
        for ax, name, data, length, dots in artists:
            angle = 2.0 * np.pi * data["s"][k] / length
            dots.set_offsets(radius * np.column_stack([np.cos(angle), np.sin(angle)]))
            dots.set_array(data["v"][k])
            ax.set_title(f"{name}, t = {k * DT * EVERY:.0f} s, slowest {data['v'][k].min():.1f} m/s", fontsize=10)

    save_gif(fig, draw, range(0, len(hesitant[0]["v"]), 12), RESULTS / "animation.gif", fps=10, dpi=70)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--part", help="only these drives, separated by commas, without tables and figures")
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        from measure import PARTS
        for part in args.part.split(",") if args.part else PARTS:
            save(part, PARTS[part](args.port))
            print(part, "done", flush=True)
    if not args.part:
        with ProcessPoolExecutor(5) as pool:
            report(pool)
