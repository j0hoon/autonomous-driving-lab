"""Topic 04-01 on CARLA's GNSS: position and speed of cars that stop at lights. `--replot` needs no server."""
import argparse
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path.insert(0, str(ROOT / "04_estimation" / "01_kalman_filter"))

from kalman import constant_velocity, predict, steady_gain, update

RESULTS = pathlib.Path(__file__).parent / "results"
DT, GPS_STD, SETTLE = 0.1, 1.5, 200  # As in the original topic.
TUNING, TESTS = 0, (1, 2, 3)  # Recordings; the acceleration is measured on the first one only.
SCALES = (0.1, 0.3, 1.0, 3.0, 6.0, 10.0, 30.0)
R = np.array([[GPS_STD**2]])
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"


def acceleration(drives):
    """Standard deviation, and how long the acceleration lasts: the area under its autocorrelation up to the first zero."""
    pieces = [np.diff(d[:, 1]) / DT for d in drives]
    products = np.array([np.sum([a[:len(a) - lag] @ a[lag:] for a in pieces]) / np.sum([len(a) - lag for a in pieces]) for lag in range(100)])
    curve = products / products[0]
    zero = np.argmax(curve < 0.0) or len(curve)
    return np.sqrt(products[0]), DT * (curve[:zero].sum() - 0.5), curve


def correlated(std, tau):
    """Model with a third state: an acceleration that fades with the time constant tau."""
    F, keep = np.eye(3), np.exp(-DT / tau)
    F[:2, :2] = constant_velocity(DT, 1.0)[0]
    F[:, 2] = DT**2 / 2.0, DT, keep
    return F, np.diag([0.0, 0.0, std**2 * (1.0 - keep**2)])


def run_filter(drive, F, Q, start):
    """Error, own covariance and NIS of every step."""
    n, H = len(F), np.eye(1, len(F))
    x, P = np.zeros(n), np.diag([GPS_STD**2, 9.0, start**2][:n])
    x[0], rows = drive[0, 2], []
    for position, speed, reading in drive[1:]:
        x, P = predict(x, P, F, Q)
        S = P[0, 0] + GPS_STD**2
        nis = (reading - x[0]) ** 2 / S
        x, P = update(x, P, np.array([reading]), H, R)
        error = x[:2] - (position, speed)
        rows.append((*error, np.sqrt(P[0, 0]), error @ np.linalg.solve(P[:2, :2], error), nis))
    return np.array(rows)


def theory(assumed, std, tau):
    """RMSE, NEES and NIS of the two-state filter when the real acceleration has this size and duration, equation (1)."""
    F, Q = constant_velocity(DT, assumed)
    K, H = steady_gain(DT, assumed, GPS_STD)[:, None], np.eye(1, 2)
    left, P = np.eye(2) - K @ H, np.eye(2)
    for _ in range(20000):
        before = F @ P @ F.T + Q
        P = left @ before @ left.T + K @ R @ K.T
    A, W = correlated(std, tau)
    L, N, real = np.eye(3), np.vstack([K, [[0.0]]]), np.eye(3)
    L[:2, :2] = left
    for _ in range(20000):
        ahead = A @ real @ A.T + W
        real = L @ ahead @ L.T + N @ R @ N.T
    # The acceleration that acts during the step is the one before it is renewed.
    return np.sqrt(real[0, 0]), np.trace(np.linalg.solve(P, real[:2, :2])), (ahead[0, 0] + R[0, 0]) / (before[0, 0] + R[0, 0])


def score(drives, F, Q, start=0.0):
    """Mean and standard error over the drives of squared error, NEES and NIS after the filter has settled, and the share inside 2 sigma."""
    runs = [run_filter(d, F, Q, start)[SETTLE:] for d in drives]
    each = np.array([(np.mean(r[:, 0] ** 2), r[:, 3].mean(), r[:, 4].mean(), np.mean(np.abs(r[:, 0]) < 2.0 * r[:, 2])) for r in runs])
    mean, error = each.mean(axis=0), each.std(axis=0, ddof=1) / np.sqrt(len(each))
    return np.sqrt(mean[0]), error[0] / (2.0 * np.sqrt(mean[0])), *mean[1:], *error[1:]


def phases(drives, F, Q, start=0.0):
    """Mean NEES while standing, pulling away, rolling and braking."""
    parts = {"서 있을 때": [], "출발과 가속": [], "일정한 속도": [], "감속": []}
    for d in drives:
        nees, v = run_filter(d, F, Q, start)[SETTLE:, 3], d[1:, 1]
        a = np.convolve(np.gradient(v, DT), np.ones(5) / 5.0, "same")[SETTLE:]
        v = v[SETTLE:]
        standing = (v < 0.1) & (np.abs(a) < 0.3)
        for name, mask in zip(parts, (standing, ~standing & (a > 0.3), ~standing & (np.abs(a) <= 0.3), ~standing & (a < -0.3))):
            parts[name].append(nees[mask])
    return {name: np.concatenate(rows) for name, rows in parts.items()}


def report(data):
    drives = {seed: [d.astype(float) for key, d in data.items() if key.startswith(f"{seed}_") and len(d) > SETTLE + 100] for seed in (TUNING, *TESTS)}
    tests = [d for seed in TESTS for d in drives[seed]]
    std, tau, curve = acceleration(drives[TUNING])
    std_test, tau_test, curve_test = acceleration(tests)
    noise = np.concatenate([d[:, 2] - d[:, 0] for d in tests])
    lines = ["# 차와 센서", "", "| 값 | 잡음을 정한 기록 | 시험 기록 |", "| --- | ---: | ---: |", f"| 주행 수 | {len(drives[TUNING])} | {len(tests)} |",
             f"| 가속도의 표준편차 [m/s²] | {std:.2f} | {std_test:.2f} |", f"| 가속도가 이어지는 시간 [s] | {tau:.2f} | {tau_test:.2f} |",
             f"| GNSS 오차의 평균 [m] | - | {noise.mean():.3f} |", f"| GNSS 오차의 표준편차 [m] | - | {noise.std():.3f} |",
             f"| 서 있는 시간의 비율 | - | {np.mean(np.concatenate([d[:, 1] for d in tests]) < 0.1):.2f} |", ""]

    gain, model = steady_gain(DT, std, GPS_STD), constant_velocity(DT, std)
    F, Q = model
    P = np.diag([GPS_STD**2, 9.0])
    for _ in range(SETTLE):
        _, P = predict(np.zeros(2), P, F, Q)
        used = (P[:, 0] / (P[0, 0] + R[0, 0])).copy()
        _, P = update(np.zeros(2), P, np.zeros(1), np.eye(1, 2), R)
    guess, seen = theory(std, std, tau), score(tests, F, Q)
    lines += ["# 가속도의 표준편차를 정확히 알려 주었을 때", "", "| 값 | 백색 잡음이라면 | 이어지는 가속이라면, 식 (1) | CARLA (표준오차) |", "| --- | ---: | ---: | ---: |",
              f"| 위치 이득 | {gain[0]:.4f} | {gain[0]:.4f} | {used[0]:.4f} |", f"| 속도 이득 [1/s] | {gain[1]:.4f} | {gain[1]:.4f} | {used[1]:.4f} |",
              f"| 위치 RMSE [m] | {GPS_STD * np.sqrt(gain[0]):.3f} | {guess[0]:.3f} | {seen[0]:.3f} ({seen[1]:.3f}) |",
              f"| NEES | 2.00 | {guess[1]:.2f} | {seen[2]:.2f} ({seen[5]:.2f}) |", f"| NIS | 1.00 | {guess[2]:.2f} | {seen[3]:.2f} ({seen[6]:.2f}) |",
              f"| 2 sigma 안에 든 비율 | 0.954 | - | {seen[4]:.3f} |", ""]

    lines += ["# 잡음을 잘못 알려 주면", "", "| 가정 / 잰 표준편차 | 예측 RMSE [m] | CARLA RMSE [m] | 예측 NEES | CARLA NEES | 예측 NIS | CARLA NIS |", "| ---: " * 7 + "|"]
    rows = []
    for scale in SCALES:
        a, b = theory(scale * std, std, tau), score(tests, *constant_velocity(DT, scale * std))
        rows.append((a[0], b[0], a[1], b[2], a[2], b[3]))
        lines.append(f"| {scale:g} | {a[0]:.3f} | {b[0]:.3f} | {a[1]:.2f} | {b[2]:.2f} | {a[2]:.3f} | {b[3]:.3f} |")
    white = std * np.sqrt(2.0 * tau / DT)
    fixes = {"표준편차 그대로": (model, 0.0, std), f"식 (2)의 {white:.1f} m/s²": (constant_velocity(DT, white), 0.0, white), "가속도를 상태에 추가": (correlated(std, tau), std, None)}
    lines += ["", "# 고치기", "", "| 필터 | 예측 RMSE [m] | CARLA RMSE [m] (표준오차) | 예측 NEES | CARLA NEES (표준오차) | CARLA NIS | 2 sigma 안 |", "| --- " + "| ---: " * 6 + "|"]
    for name, ((F, Q), start, assumed) in fixes.items():
        if assumed:
            a = theory(assumed, std, tau)
        else:  # Its own covariance is the prediction.
            P = np.eye(3)
            for _ in range(5000):
                _, P = update(np.zeros(3), F @ P @ F.T + Q, np.zeros(1), np.eye(1, 3), R)
            a = np.sqrt(P[0, 0]), 2.0
        b = score(tests, F, Q, start)
        lines.append(f"| {name} | {a[0]:.3f} | {b[0]:.3f} ({b[1]:.3f}) | {a[1]:.2f} | {b[2]:.2f} ({b[5]:.2f}) | {b[3]:.3f} | {b[4]:.3f} |")
    split = {name: phases(tests, F, Q, start) for name, ((F, Q), start, _) in fixes.items()}
    first = next(iter(split.values()))
    lines += ["", "# 차가 무엇을 하고 있을 때 틀리는가 (NEES 평균, 2가 정상)", "", "| 필터 | " + " | ".join(first) + " |", "| --- " + "| ---: " * len(first) + "|",
              "| 시간의 비율 | " + " | ".join(f"{len(v) / sum(map(len, first.values())):.2f}" for v in first.values()) + " |"]
    lines += [f"| {name} | " + " | ".join(f"{v.mean():.2f}" for v in parts.values()) + " |" for name, parts in split.items()]
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    consistency(np.array(rows), white / std, curve, curve_test, tau)
    one_drive(max(tests, key=lambda d: (np.diff(d[SETTLE:, 1]) ** 2).sum()), fixes)


def consistency(rows, best, curve, curve_test, tau):
    fig, axes = plt.subplots(1, 4, figsize=(17, 3.9))
    t = DT * np.arange(len(curve))
    axes[0].plot(t, curve, color=GRAY, label="CARLA, tuning drives")
    axes[0].plot(t, curve_test, color=BLUE, label="CARLA, test drives")
    axes[0].plot(t, np.exp(-t / tau), "--", color=ORANGE, label=f"exp(-t / {tau:.1f} s)")
    axes[0].plot([0, DT, 10], [1, 0, 0], color=RED, linewidth=1, label="white, as the filter believes")
    axes[0].set(title="How long acceleration lasts", xlabel="lag [s]", ylabel="autocorrelation")
    for ax, column, title, target in zip(axes[1:], (0, 2, 4), ("position RMSE [m]", "mean NEES", "mean NIS"), (None, 2.0, 1.0)):
        ax.semilogx(SCALES, rows[:, column], "--", color=ORANGE, label="predicted")
        ax.semilogx(SCALES, rows[:, column + 1], "o", color=BLUE, label="CARLA")
        ax.axvline(best, color=GREEN, linewidth=1, label="equation (2)")
        if target:
            ax.axhline(target, color=GRAY, label="consistent")
            ax.set_yscale("log")
        ax.set(title=title, xlabel="assumed / measured acceleration std")
    axes[1].axhline(GPS_STD, color=GRAY, label="GNSS only")
    axes[1].set_ylim(0.0, 3.0)
    save(fig, "consistency.png")


def one_drive(drive, fixes):
    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
    t = DT * np.arange(len(drive))
    axes[0].plot(t, drive[:, 1], color=BLUE, label="speed [m/s]")
    axes[0].plot(t, np.gradient(drive[:, 1], DT), color=ORANGE, linewidth=1, label="acceleration [m/s²]")
    axes[0].set(title="One test drive")
    for ax, (name, title, color) in zip(axes[1:], ((0, "assumed noise = measured acceleration std", RED), (2, "acceleration as a third state", GREEN))):
        (F, Q), start, _ = list(fixes.values())[name]
        r = run_filter(drive, F, Q, start)
        ax.plot(t[1:], r[:, 0], color=color, label="position error [m]")
        ax.fill_between(t[1:], -2.0 * r[:, 2], 2.0 * r[:, 2], color=color, alpha=0.15, label="filter's own 2 sigma")
        ax.set(title=title, ylim=(-5, 5))
    axes[-1].set_xlabel("time [s]")
    save(fig, "drive.png")


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=130)
    plt.close(fig)


def measure(port, seeds):
    """Each recording goes to its own file, so that they can also be made one at a time; the last one joins them."""
    import traffic
    for seed in seeds:
        drives = traffic.record(port, GPS_STD, seed, seconds=65.0)
        np.savez_compressed(RESULTS / f"part_{seed}.npz", **{f"{seed}_{name}": d for name, d in drives.items()})
    parts = [RESULTS / f"part_{seed}.npz" for seed in (TUNING, *TESTS)]
    if all(p.exists() for p in parts):
        np.savez_compressed(RESULTS / "data.npz", **{k: v.astype(np.float32) for p in parts for k, v in load(p).items()})
        for p in parts:
            p.unlink()


def load(file):
    with np.load(file) as data:
        return dict(data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    parser.add_argument("--seeds", type=int, nargs="*", default=(TUNING, *TESTS), help="record only these")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        measure(args.port, args.seeds)
    if args.replot or len(args.seeds) > 1:
        report(load(RESULTS / "data.npz"))
