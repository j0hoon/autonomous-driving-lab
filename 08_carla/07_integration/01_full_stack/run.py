"""The full stack drives a CARLA car through Town10HD. `--replot` needs only the saved results, no server. Several ports share the work."""
import argparse
import json
import os
import pathlib
import shutil
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import t as t_table

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from loop import OTHER_CAR, ModelBody, Settings, drive, scene, stack, summary, world

from adlab.animation import Car, save_gif
from adlab.simulation import CONTROL_DT

RESULTS = pathlib.Path(__file__).parent / "results"
PARTS = RESULTS / "parts"  # Single drives while the measurement runs.
GRAY, BLUE, ORANGE, RED, GREEN, INK = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669", "#111827"
FIRST_SEED, MODEL_RUNS, CARLA_RUNS = 5000, 100, 8  # The seeds of topic 07-01.
OLD = Settings(measured=False, gyro=False, gains=False, slip=False, track_speed=False, box=False, plan_every=10)
VARIANTS = {
    "full": ("전체 스택", "full stack", Settings()),
    "old": ("07장 그대로", "as in chapter 07", OLD),
    "old_gains": ("07장 그대로, 조향 게인만 고침", "chapter 07, new steering gains", replace(OLD, gains=True)),
    "old_gyro": ("07장 그대로, 위치 추정만 고침", "chapter 07, new localiser", replace(OLD, gyro=True)),
    "slip": ("미끄럼 보정 없음", "no slip correction", Settings(slip=False)),
    "speed": ("속도 되먹임 없음", "no speed feedback", Settings(track_speed=False)),
    "box": ("상자 맞춤 없음", "no box fit", Settings(box=False)),
    "slow": ("0.5초마다 계획", "new plan every 0.5 s", Settings(plan_every=10)),
    "predict": ("예측 없음", "no prediction", Settings(predict=False)),
    "guard": ("안전 필터 없음", "no safety filter", Settings(guard=False)),
}
FINE = {f"fine_{name}": replace(VARIANTS[name][2], gps_std=0.05) for name in ("full", "slip", "box")}  # Model only: a GPS good enough to show small faults.
KEPT = ("full", "old", "predict")  # Drives whose history is saved for the figures.


def model_drive(job):
    name, seed = job
    return summary(drive(ModelBody(), seed, FINE[name] if name in FINE else VARIANTS[name][2]))


def pack(rows):
    """Every second step: time, true pose, steering, speed, place, lateral error, requested accelerations, gap, others, tracks."""
    return np.array([np.r_[r["t"], r["truth"], r["steer"], r["v"], r["s"], r["lateral"], r["wanted"], r["accel"], r["gap"],
                           np.ravel(r["actors"]), np.ravel(r["tracks"])] for r in rows[::2] + rows[-1:]], dtype=np.float32)


def carla_drives(job):
    """All the drives of one server. Each one is saved at once, so an interrupted measurement can go on."""
    from carla_body import carla_body
    port, work = job
    with carla_body(port) as body:
        for name, seed in work:
            rows = drive(body, seed, VARIANTS[name][2])
            np.savez_compressed(PARTS / f"{name}_{seed}.npz", history=pack(rows), summary=json.dumps(summary(rows), default=float))
            print(port, name, seed, f"gap {min(r['gap'] for r in rows):.2f}", flush=True)


def measure(ports, names):
    """Drive whatever is not in PARTS yet, then gather everything into the results."""
    PARTS.mkdir(exist_ok=True)
    jobs = [(name, FIRST_SEED + k) for k in range(CARLA_RUNS) for name in names]
    missing = [job for job in jobs if not (PARTS / f"{job[0]}_{job[1]}.npz").exists()]
    if missing:
        with ProcessPoolExecutor(len(ports)) as pool:
            list(pool.map(carla_drives, [(port, missing[i::len(ports)]) for i, port in enumerate(ports)]))
    parts = {job: np.load(PARTS / f"{job[0]}_{job[1]}.npz") for job in jobs}
    keep("carla.json", {name: [json.loads(str(parts[name, FIRST_SEED + k]["summary"])) for k in range(CARLA_RUNS)] for name in names})
    earlier = dict(np.load(RESULTS / "drives.npz")) if (RESULTS / "drives.npz").exists() else {}
    np.savez_compressed(RESULTS / "drives.npz", **earlier | {f"{name}_{seed}": part["history"] for (name, seed), part in parts.items() if name in KEPT})
    for one in parts.values():
        one.close()
    shutil.rmtree(PARTS)


def keep(file, runs):
    """Add the runs to those that the file already has."""
    file = RESULTS / file
    earlier = json.loads(file.read_text(encoding="utf-8")) if file.exists() else {}
    file.write_text(json.dumps(earlier | runs, default=float), encoding="utf-8")


def predict(names):
    jobs = [(name, FIRST_SEED + k) for name in names for k in range(MODEL_RUNS)]
    with ProcessPoolExecutor(max(1, min(os.cpu_count() - 8, 24))) as pool:
        runs = list(pool.map(model_drive, jobs, chunksize=2))
    keep("model.json", {name: runs[i * MODEL_RUNS:(i + 1) * MODEL_RUNS] for i, name in enumerate(names)})


def table(runs):
    lines = ["| 구성 | 충돌 | 차선 이탈 | 횡오차 RMS [m] | 추정의 몫 [m] | 제어의 몫 [m] | 방향각 추정 오차 [deg] | 바퀴 속도 RMS [deg/s] | 계획이 없던 시간 [s] | 보행자와 최소 간격 [m] | 상대 차와 최소 간격 [m] | 주행 시간 [s] |",
             "| --- " + "| ---: " * 11 + "|"]
    for name, (title, _, _) in VARIANTS.items():
        q = runs[name]
        middle = [np.median([r[key] for r in q]) for key in ("rms", "estimation", "control", "yaw", "wheel", "lost", "walker", "car", "time")]
        lines.append(f"| {title} | {sum(r['crash'] for r in q)}/{len(q)} | {sum(r['left'] for r in q)}/{len(q)} | " + " | ".join(f"{m:.{d}f}" for m, d in zip(middle, (2, 2, 2, 2, 0, 2, 2, 2, 1))) + " |")
    return lines


def paired(runs, name, base="full"):
    """Mean difference of the RMS lateral error to the same seeds of the full stack, and the half width of its 95 % interval [cm]."""
    gap = 100.0 * np.array([a["rms"] - b["rms"] for a, b in zip(runs[name], runs[base])])
    return f"{gap.mean():+.1f} ± {t_table.ppf(0.975, len(gap) - 1) * gap.std(ddof=1) / np.sqrt(len(gap)):.1f}"


def report():
    model, real = (json.loads((RESULTS / name).read_text(encoding="utf-8")) for name in ("model.json", "carla.json"))
    lines = [f"# 측정 모델의 예측 (시드 {MODEL_RUNS}개, 중앙값)", "", *table(model), "", f"# CARLA (시드 {CARLA_RUNS}개, 중앙값)", "", *table(real), "",
             f"# 전체 스택과 같은 시드끼리 비교한 횡오차 RMS의 차이 [cm] (평균과 95% 구간)", "", "| 구성 | 모델 | CARLA | GPS 잡음이 0.05 m일 때, 모델 |", "| --- | ---: | ---: | ---: |"]
    for name, (title, _, _) in VARIANTS.items():
        if name != "full":
            lines.append(f"| {title} | {paired(model, name)} | {paired(real, name)} | {paired(model, f'fine_{name}', 'fine_full') if f'fine_{name}' in FINE else '-'} |")
    lines += ["", f"GPS 잡음이 0.05 m면 전체 스택의 횡오차 RMS는 {100 * np.median([r['rms'] for r in model['fine_full']]):.1f} cm다."]
    lines += ["", f"# 같은 시드 {CARLA_RUNS}개에서 모델과 CARLA", "", "| 구성 | 충돌, 모델 | 충돌, CARLA | 횡오차 RMS, 모델 [m] | CARLA [m] | 상대 차와 최소 간격, 모델 [m] | CARLA [m] |", "| --- " + "| ---: " * 6 + "|"]
    for name, (title, _, _) in VARIANTS.items():
        pair = model[name][:CARLA_RUNS], real[name]
        cells = [f"{sum(r['crash'] for r in q)}" for q in pair] + [f"{np.median([r[key] for r in q]):.2f}" for key in ("rms", "car") for q in pair]
        lines.append(f"| {title} | " + " | ".join(cells) + " |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    fig, axes = plt.subplots(1, 2, figsize=(13, 5.4), sharey=True)
    for ax, key, label, title in ((axes[0], "rms", "RMS lateral error [m]", "Staying in the lane"), (axes[1], "gap", "smallest gap of the drive [m]", "Staying away from others")):
        for row, name in enumerate(VARIANTS):
            shake = np.random.default_rng(row).uniform(-0.28, 0.28, MODEL_RUNS)
            ax.plot([r[key] for r in model[name]], row + shake, ".", color=GRAY, alpha=0.45, markersize=5, label="model, 100 drives" if row == 0 else None)
            ax.plot([r[key] for r in real[name]], np.full(CARLA_RUNS, row), "o", color=BLUE, markersize=6, alpha=0.8, label=f"CARLA, {CARLA_RUNS} drives" if row == 0 else None)
        ax.set(xlabel=label, title=title)
        ax.grid(alpha=0.3)
    axes[1].axvline(0.0, color=RED, label="crash")
    axes[0].set_yticks(range(len(VARIANTS)), [label for _, label, _ in VARIANTS.values()])
    axes[0].invert_yaxis()
    for ax in axes:
        ax.legend(loc="lower right", fontsize=8)
    save(fig, "ablation.png")
    drives = np.load(RESULTS / "drives.npz")
    hit = min((k for k in range(CARLA_RUNS) if not real["full"][k]["crash"]), key=lambda k: real["predict"][k]["walker"]) + FIRST_SEED  # Where prediction matters most to the pedestrian.
    story(drives[f"full_{hit}"], hit)
    animate(drives, hit)


def save(fig, name):
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=130)
    plt.close(fig)


def story(rows, seed):
    """One CARLA drive of the full stack."""
    road, t = scene(seed)[0], rows[:, 0]
    fig, axes = plt.subplots(3, 1, figsize=(8, 7.5), sharex=True, height_ratios=[2, 1, 1])
    axes[0].plot(t, rows[:, 6] + stack.FRONT, color=BLUE, label="our front bumper")
    for i, (label, color, half) in enumerate([("pedestrian", ORANGE, 0.3), ("other car", RED, OTHER_CAR[0])]):
        s, d, _ = stack.to_lane(road, rows[:, 11 + 3 * i:13 + 3 * i])
        axes[0].fill_between(t, s - half, s + half, where=np.abs(d) < world.HALF_LANE, color=color, alpha=0.5, label=f"{label} in our lane")
    axes[0].set(ylabel="distance along road [m]", title="One drive of the full stack in CARLA Town10HD")
    axes[1].plot(t, rows[:, 5], color=BLUE, label="speed [m/s]")
    axes[1].fill_between(t, 0, 11, where=rows[:, 9] < rows[:, 8] - 0.05, color=RED, alpha=0.3, label="safety filter acts")
    axes[1].set(ylabel="speed [m/s]", ylim=(0, 11))
    axes[2].plot(t, rows[:, 7], color=BLUE, label="true lateral error")
    for side in (-1, 1):
        axes[2].axhline(side * (world.HALF_LANE - stack.HALF_WIDTH), color=GRAY, linestyle="--", label="leaves the lane" if side > 0 else None)
    axes[2].set(xlabel="time [s]", ylabel="lateral [m]", ylim=(-1.1, 1.1))
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(loc="upper left" if ax is axes[0] else "lower right", fontsize=8)
    save(fig, "story.png")


def animate(drives, seed, seconds=34.0):
    """The same CARLA scene with and without prediction."""
    from matplotlib.patches import Circle, Polygon
    road = scene(seed)[0]
    fig, axes = plt.subplots(2, 1, figsize=(8, 6))
    artists = []
    for ax, name, color in ((axes[0], "full", BLUE), (axes[1], "predict", ORANGE)):
        for d, style in ((-world.HALF_LANE, "-"), (world.HALF_LANE, "-"), (0.0, "--")):
            ax.plot(road.x - d * np.sin(road.yaw), road.y + d * np.cos(road.yaw), style, color=GRAY, linewidth=1)
        ax.set(aspect="equal")
        ax.tick_params(labelsize=8)
        artists.append((ax, drives[f"{name}_{seed}"], VARIANTS[name][1], Car(ax, color), ax.add_patch(Circle((0, 0), 0.6, color=RED, zorder=6)),
                        ax.add_patch(Polygon(np.zeros((4, 2)), color=RED, alpha=0.6, zorder=5)), ax.plot([], [], "x", color=INK, markersize=5, zorder=7)[0],
                        ax.text(0.98, 0.93, "", transform=ax.transAxes, ha="right", va="top", color=RED, fontsize=11)))

    def draw(k):
        for ax, rows, title, car, walker, other, tracks, note in artists:
            r = rows[min(k, len(rows) - 1)]
            car.set(*r[1:5])
            walker.center = r[11:13]
            other.set_xy(world.corners(*r[14:17], *OTHER_CAR))
            tracks.set_data(r[[17, 19]], r[[18, 20]])
            ax.set(xlim=(r[1] - 12, r[1] + 43), ylim=(r[2] - 11, r[2] + 9))
            ax.set_title(f"{title}   {r[5]:.0f} m/s", loc="left", fontsize=10, color=INK)
            note.set_text("crash" if r[10] <= 0.0 else "braking" if r[9] < -1.5 else "")

    save_gif(fig, draw, range(0, round(seconds / CONTROL_DT / 2), 3), RESULTS / "animation.gif", fps=8, dpi=70)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--ports", type=int, nargs="+", default=[2000])
    parser.add_argument("--only", choices=["model", "carla"])
    parser.add_argument("--variants", nargs="+", choices=[*VARIANTS, *FINE], default=[*VARIANTS, *FINE])
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot and args.only != "carla":
        predict(args.variants)
    if not args.replot and args.only != "model":
        measure(args.ports, [name for name in args.variants if name in VARIANTS])
    if args.only != "model":
        report()
