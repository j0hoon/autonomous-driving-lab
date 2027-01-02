"""Topic 04-04 on CARLA's IMU and GNSS: a hill, a straight highway and an elevated railway. `--replot` needs no server."""
import argparse
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = pathlib.Path(__file__).parent
sys.path[:0] = [str(HERE), str(HERE.parents[2] / "04_estimation" / "04_eskf")]

from eskf import BA, BG, ESKF, GRAVITY, P, TH, ImuNoise, exp_so3, log_so3

RESULTS = HERE / "results"
DT, GPS_EVERY, GPS_STD, NOISE, RUNS = 0.01, 100, 1.0, ImuNoise(), 60  # As in the original topic.
START_STD = np.repeat([1.0, 0.5, np.deg2rad(3.0), 0.05, np.deg2rad(0.1)], 3)
NEVER = (1e9, 1e9)
NAMES = {"highway": "고속도로 직선", "city": "도심"}
LABELS = {"highway": "straight highway", "city": "city with turns"}
COLORS = {"highway": "#DC2626", "city": "#2563EB"}
RAIL = (-135.0, 128.0, -128.0)  # The railway stands over the road where x is smaller than the first number and y between the others.
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"


def truth_of(rows):
    """Position, velocity and attitude at every step, and the IMU reading that belongs to the step that follows."""
    p, R, _, accel, gyro, _ = np.split(rows, np.cumsum([3, 9, 3, 3, 3]), axis=1)
    R = R.reshape(-1, 3, 3)
    v = (p[2:] - p[:-2]) / (2.0 * DT)  # CARLA's get_velocity belongs to the centre of mass, not to the sensor.
    return p[1:-1], v, R[1:-1], accel[2:], gyro[2:]


def moving(rows):
    """Drop the run-up from standstill."""
    speed = np.linalg.norm(np.diff(rows[:, :3], axis=0), axis=1) / DT
    return rows[np.argmax(speed > 0.9 * np.median(speed)):]


def check(rows):
    """Largest error of position, and RMS error of every IMU axis, against what the recorded motion demands."""
    p, R, _, accel, gyro, fix = np.split(rows, np.cumsum([3, 9, 3, 3, 3]), axis=1)
    R = R.reshape(-1, 3, 3)
    force = np.einsum("kji,kj->ki", R[2:], np.diff(p, 2, axis=0) / DT**2 - GRAVITY)
    turn = np.array([log_so3(a.T @ b) / DT for a, b in zip(R[:-1], R[1:])])
    later = lambda want, got, lag: np.sqrt(np.mean((want[5:-5] - got[5 + lag:len(got) - 5 + lag]) ** 2, axis=0))
    return np.abs(fix - p).max(), (force - accel[2:]).mean(axis=0), later(force, accel[2:], 0), turn[1:], gyro[2:], accel[2:]


def ideal(truth):
    """The same poses with IMU readings that reproduce them exactly under the filter's own integration, as in the original topic."""
    p, v, R, _, _ = truth
    world = np.diff(v, axis=0) / DT
    p = np.vstack([p[0], p[0] + np.cumsum(v[:-1] * DT + 0.5 * world * DT**2, axis=0)])
    accel = np.einsum("kji,kj->ki", R[:-1], world - GRAVITY)
    gyro = np.array([log_so3(a.T @ b) / DT for a, b in zip(R[:-1], R[1:])])
    return p, v, R, np.vstack([accel, accel[-1:]]), np.vstack([gyro, gyro[-1:]])


def drift(truth, tilt=0.0, accel_bias=0.0, gyro_bias=0.0, flat=False):
    """Dead reckoning without noise from the true start. `flat`: a filter that only knows the heading."""
    p, v, R, accel, gyro = truth
    nose = R[0] @ exp_so3(np.array([0.0, tilt, 0.0]))
    eskf, out = ESKF(p[0], v[0], nose, np.eye(15)), []
    if flat:
        yaw = np.arctan2(R[0][1, 0], R[0][0, 0])
        eskf.R = exp_so3(np.array([0.0, 0.0, yaw]))
    for a, w in zip(accel[:-1], gyro[:-1]):
        if flat:
            a, w = np.array([a[0], a[1], -GRAVITY[2]]), np.array([0.0, 0.0, w[2]])
        world = eskf.R @ (a + [accel_bias, 0.0, 0.0]) + GRAVITY  # The mean part of ESKF.predict, without its covariance.
        eskf.p, eskf.v, eskf.R = eskf.p + eskf.v * DT + 0.5 * world * DT**2, eskf.v + world * DT, eskf.R @ exp_so3((w + [0.0, gyro_bias, 0.0]) * DT)
        out.append(eskf.p)
    return np.array(out) - p[1:]


def estimate(job):
    """Run the filter from a random initial error; rows hold (error, own std, NEES) once per second. GNSS is off in `outage` [s]."""
    truth, seed, outage, tilt_scale = job
    rng, spread = np.random.default_rng(seed), START_STD * np.repeat([1.0, 1.0, tilt_scale, 1.0, 1.0], 3)
    p, v, R, accel, gyro = truth
    start = spread * rng.normal(size=15)
    ba, bg = start[BA].copy(), start[BG].copy()
    eskf = ESKF(p[0] - start[:3], v[0] - start[3:6], R[0] @ exp_so3(-start[TH]), np.diag(spread**2), NOISE)
    rows = []
    for k in range(len(accel) - 1):
        eskf.predict(accel[k] + ba + rng.normal(0.0, NOISE.accel, 3), gyro[k] + bg + rng.normal(0.0, NOISE.gyro, 3), DT)
        ba = ba + rng.normal(0.0, NOISE.accel_bias * np.sqrt(DT), 3)
        bg = bg + rng.normal(0.0, NOISE.gyro_bias * np.sqrt(DT), 3)
        if (k + 1) % GPS_EVERY == 0:
            fix = p[k + 1] + rng.normal(0.0, GPS_STD, 3)
            if not outage[0] < (k + 1) * DT <= outage[1]:
                eskf.update_position(fix, GPS_STD)
            error = eskf.error(p[k + 1], v[k + 1], R[k + 1], ba, bg)
            rows.append(np.concatenate([error, np.sqrt(np.diag(eskf.cov)), [error @ np.linalg.solve(eskf.cov, error)]]))
    return np.array(rows)


def under_rail(p):
    """First and last second under the railway."""
    inside = np.flatnonzero((p[:, 0] < RAIL[0]) & (p[:, 1] < RAIL[1]) & (p[:, 1] > RAIL[2]))
    return int(inside[0] * DT), int(inside[-1] * DT)


def report(data, pool):
    rows = {name: moving(data[name].astype(float)) for name in NAMES}
    truth = {name: truth_of(r) for name, r in rows.items()}
    lines = ["# 잡음 없는 센서의 확인", "", "| 기록 | 길이 [s] | 거리 [m] | 높이의 범위 [m] | GNSS와 참값의 최대 차이 [mm] | 가속도계의 평균 오차 [m/s²] | RMS 오차 [m/s²] | 자이로의 RMS 오차 [deg/s] |", "| --- " + "| ---: " * 7 + "|"]
    for name, r in rows.items():
        gap, mean, rms, turn, gyro, accel = check(r)
        lines.append(f"| {NAMES[name]} | {len(r) * DT:.0f} | {np.linalg.norm(np.diff(r[:, :3], axis=0), axis=1).sum():.0f} | {np.ptp(r[:, 2]):.1f} | {1e3 * gap:.2f} | {np.abs(mean).max():.4f} | "
                     + ", ".join(f"{x:.3f}" for x in rms) + " | " + ", ".join(f"{np.rad2deg(x):.2f}" for x in np.sqrt(np.mean((turn - gyro) ** 2, axis=0))) + " |")
    _, _, _, turn, gyro, accel = check(rows["city"])
    lines += ["", "도심 기록에서 자이로와 참 회전의 상관계수는 " + ", ".join(f"{np.corrcoef(turn[:, i], gyro[:, i])[0, 1]:.3f}" for i in range(3)) + f"(x, y, z)이고, 가속도계 z축의 평균은 {accel[:, 2].mean():.2f} m/s²다.", ""]

    g, tilt, accel_bias, gyro_bias = 9.81, np.deg2rad(0.1), 0.01, np.deg2rad(0.01)
    straight = truth["highway"]
    clean = drift(straight)
    cases = (("기울기 0.1 deg", "tilt 0.1 deg", dict(tilt=tilt), lambda t: g * tilt * t**2 / 2, BLUE), ("가속도 편향 0.01 m/s²", "accel bias 0.01 m/s²", dict(accel_bias=accel_bias), lambda t: accel_bias * t**2 / 2, GREEN),
             ("자이로 편향 0.01 deg/s", "gyro bias 0.01 deg/s", dict(gyro_bias=gyro_bias), lambda t: g * gyro_bias * t**3 / 6, RED))
    times = [s for s in (10, 30, 50) if s < len(clean) * DT]
    at = lambda error, s: np.linalg.norm(error[round(s / DT) - 1])
    lines += ["# IMU만으로 달리기 (고속도로)", "", "| 오차의 원인 | " + " | ".join(f"{s}초, 예측 [m] | CARLA [m]" for s in times) + " |", "| --- " + "| ---: " * (2 * len(times)) + "|",
              "| 없음 | " + " | ".join(f"0.00 | {at(clean, s):.2f}" for s in times) + " |"]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    t = DT * np.arange(1, len(clean) + 1)
    axes[0].loglog(t, np.linalg.norm(clean, axis=1), color="#111827", label="no error added")
    for name, label, options, formula, color in cases:
        error = drift(straight, **options)
        lines.append(f"| {name} | " + " | ".join(f"{formula(s):.2f} | {at(error - clean, s):.2f}" for s in times) + " |")
        axes[0].loglog(t, np.linalg.norm(error - clean, axis=1), color=color, label=label)
        axes[0].loglog(t, formula(t), "--", color=GRAY)
    axes[0].set(xlabel="time without GNSS [s]", ylabel="position error [m]", title="Highway, IMU only (dashed: predicted)", xlim=(1, None), ylim=(1e-3, None))

    city = truth["city"]
    full, flat = drift(city), drift(city, flat=True)
    lines += ["", "# 기울기를 무시하면 (도심의 언덕, 더한 오차 없음)", "", "| 시간 [s] | 높이 [m] | 3차원 자세로 적분한 오차 [m] | 평지라고 믿고 적분한 수평 오차 [m] |", "| ---: " * 4 + "|"]
    for s in (5, 10, 15, 20, 30):
        lines.append(f"| {s} | {city[0][round(s / DT), 2] - city[0][0, 2]:.1f} | {at(full, s):.2f} | {np.hypot(*flat[round(s / DT) - 1, :2]):.1f} |")
    t = DT * np.arange(1, len(full) + 1)
    axes[1].plot(t, np.hypot(*flat[:, :2].T), color=RED, label="believes the road is flat [m]")
    axes[1].plot(t, np.linalg.norm(full, axis=1), color=BLUE, label="3D attitude [m]")
    axes[1].plot(t, city[0][1:, 2] - city[0][0, 2], color=GRAY, label="height of the road [m]")
    axes[1].set(xlabel="time [s]", ylabel="[m]", title="City hill, IMU only, no error added", xlim=(0, 30), ylim=(0, 60))
    save(fig, "drift.png")

    lines += ["", f"# 직진하면 방향을 모른다 ({RUNS}회, 마지막 10초)", "", "| 주행 | 위치 RMSE (축별) [m] | 방향각 RMSE [deg] | 필터가 믿는 값 [deg] | 기울기 RMSE [deg] | 가속도 편향 RMSE [m/s²] | NEES (10초 이후, 일관되면 15) |", "| --- " + "| ---: " * 6 + "|"]
    fig, axes = plt.subplots(1, 3, figsize=(16, 4))
    for name in NAMES:
        runs = np.array(list(pool.map(estimate, [(tuple(x[:6001] for x in truth[name]), seed, NEVER, 1.0) for seed in range(RUNS)])))
        last = lambda index: np.sqrt(np.mean(runs[:, -10:, index] ** 2))
        nees = runs[:, 10:, 30].mean(axis=1)
        lines.append(f"| {NAMES[name]} | {last(P):.2f} | {np.rad2deg(last(8)):.2f} | {np.rad2deg(runs[:, -10:, 23].mean()):.2f} | {np.rad2deg(last(slice(6, 8))):.3f} | {last(BA):.4f} | {nees.mean():.1f} ± {nees.std(ddof=1) / np.sqrt(RUNS):.1f} |")
        t = np.arange(1, runs.shape[1] + 1)
        axes[0].plot(t, np.rad2deg(np.sqrt(np.mean(runs[:, :, 8] ** 2, axis=0))), color=COLORS[name], label=LABELS[name])
        axes[0].plot(t, np.rad2deg(runs[:, :, 23].mean(axis=0)), "--", color=COLORS[name])
        push = np.linalg.norm(np.diff(truth[name][1][:6001:50, :2], axis=0) / 0.5, axis=1)
        axes[1].plot(0.5 * np.arange(len(push)), push, color=COLORS[name], label=LABELS[name])
    axes[0].set(xlabel="time [s]", ylabel="yaw error RMS [deg]", title="Yaw (dashed: filter's own std)", ylim=(0, None))
    axes[1].set(xlabel="time [s]", ylabel="horizontal acceleration [m/s²]", title="What makes the yaw visible")

    lines += ["", f"# NEES가 15보다 큰 까닭 ({RUNS}회, 괄호는 첫 열과의 차이와 그 표준오차)", "", "| 주행 | 그대로 | 이산 적분에 꼭 맞춘 IMU | 처음 자세의 표준편차를 3도에서 0.6도로 | 둘 다 |", "| --- " + "| ---: " * 4 + "|"]
    for name in NAMES:
        cells = []
        for source, scale in ((truth[name], 1.0), (ideal(truth[name]), 1.0), (truth[name], 0.2), (ideal(truth[name]), 0.2)):
            cells.append(np.array([r[10:, 30].mean() for r in pool.map(estimate, [(tuple(x[:6001] for x in source), seed, NEVER, scale) for seed in range(RUNS)])]))
        lines.append(f"| {NAMES[name]} | {cells[0].mean():.1f} | " + " | ".join(f"{c.mean():.1f} ({(c - cells[0]).mean():+.1f} ± {(c - cells[0]).std(ddof=1) / np.sqrt(RUNS):.1f})" for c in cells[1:]) + " |")

    begin, end = under_rail(city[0])
    runs = np.array(list(pool.map(estimate, [(city, seed, (begin, end), 1.0) for seed in range(RUNS)])))
    distance, own = np.sqrt(np.mean(np.sum(runs[:, :, :2] ** 2, axis=2), axis=0)), np.sqrt(np.sum(runs[:, :, 15:17] ** 2, axis=2)).mean(axis=0)
    lines += ["", f"# 고가 철도 밑에서 GNSS가 끊기면 (도심 {begin}초부터 {end}초까지, {RUNS}회)", "", "| 끊긴 시간 [s] | 수평 위치 RMSE [m] | 필터가 믿는 값 [m] |", "| ---: " * 3 + "|"]
    for lost in (0, 5, 10, 20, end - begin):
        lines.append(f"| {lost} | {distance[begin - 1 + lost]:.2f} | {own[begin - 1 + lost]:.2f} |")
    if len(distance) > end + 2:
        lines.append(f"| 다시 잡힌 뒤 3초 | {distance[end + 2]:.2f} | {own[end + 2]:.2f} |")
    t = np.arange(1, len(distance) + 1)
    axes[2].axvspan(begin, end, color="#E5E7EB", label="under the railway, no GNSS")
    axes[2].plot(t, distance, color=BLUE, label="horizontal error, RMS")
    axes[2].plot(t, own, "--", color=GRAY, label="filter's own std")
    axes[2].set(xlabel="time [s]", ylabel="[m]", title="City drive")
    save(fig, "observability.png")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=130)
    plt.close(fig)


def measure(port, names):
    """One file per drive; the last one joins them."""
    import drive
    for name in names:
        np.savez_compressed(RESULTS / f"part_{name}.npz", **{name: drive.record(port, name)})
    join()


def load(file):
    with np.load(file) as data:
        return dict(data)


def join():
    parts = [RESULTS / f"part_{name}.npz" for name in NAMES]
    if all(p.exists() for p in parts):
        np.savez_compressed(RESULTS / "data.npz", **{k: v for p in parts for k, v in load(p).items()})
        for p in parts:
            p.unlink()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    parser.add_argument("--drives", nargs="*", default=list(NAMES), help="record only these")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        measure(args.port, args.drives)
    if args.replot or len(args.drives) == len(NAMES):
        with ProcessPoolExecutor(5) as pool:
            report(load(RESULTS / "data.npz"), pool)
