import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import osqp
from scipy import sparse
from adlab.animation import save_gif

from qp import normal_equations, projected_gradient, qr_least_squares

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
EPS = np.finfo(float).eps


def conditioning_experiment():
    """Fit polynomials of growing degree to a 100 m road and compare the recovered coefficients."""
    x = np.linspace(0.0, 100.0, 200)
    degrees = range(1, 9)
    conditions, normal, qr, centred = [], [], [], []
    for degree in degrees:
        truth = np.ones(degree + 1)
        a = np.vander(x / 100.0, degree + 1, increasing=True)
        conditions.append(np.linalg.cond(a))
        normal.append(np.abs(normal_equations(a, a @ truth) - truth).max())
        qr.append(np.abs(qr_least_squares(a, a @ truth) - truth).max())
        a = np.vander((x - 50.0) / 50.0, degree + 1, increasing=True)
        centred.append((np.linalg.cond(a), np.abs(normal_equations(a, a @ truth) - truth).max()))
    conditions = np.array(conditions)
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.loglog(conditions, EPS * conditions**2, "--", color=RED, label=r"predicted scale $\epsilon\,cond^2$")
    ax.loglog(conditions, EPS * conditions, "--", color=BLUE, label=r"predicted scale $\epsilon\,cond$")
    ax.loglog(conditions, normal, "o", color=RED, label="normal equations")
    ax.loglog(conditions, qr, "o", color=BLUE, label="QR")
    ax.set(xlabel="condition number of A", ylabel="largest coefficient error", title="Polynomial road fit, degree 1 to 8")
    save(fig, "conditioning.png")
    return ["| 차수 | cond(A) | 정규방정식 예측 규모 | 정규방정식 측정 | QR 예측 규모 | QR 측정 | 중심 이동 후 cond(A) | 중심 이동 후 정규방정식 |",
            "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
            *(f"| {k} | {c:.1e} | {EPS * c**2:.0e} | {n:.0e} | {EPS * c:.0e} | {q:.0e} | {m[0]:.1e} | {m[1]:.0e} |"
              for k, c, n, q, m in zip(degrees, conditions, normal, qr, centred))]


def problem(condition, angle=np.deg2rad(35.0), center=(2.0, 1.2)):
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c, -s], [s, c]])
    p = rotation @ np.diag([1.0, condition]) @ rotation.T
    return p, -p @ np.array(center)


def solve_osqp(p, g, lower, upper):
    solver = osqp.OSQP()
    solver.setup(sparse.csc_matrix(np.triu(p)), g, sparse.eye(len(g), format="csc"), lower, upper,
                 verbose=False, eps_abs=1e-9, eps_rel=1e-9, max_iter=100000)
    return solver.solve().x


def clipping_experiment():
    lower, upper = -np.ones(2), np.ones(2)
    rows = []
    for condition in (1.0, 3.0, 10.0, 30.0):
        p, g = problem(condition)
        center = np.linalg.solve(p, -g)

        def excess(u):
            return 0.5 * (u - center) @ p @ (u - center)

        clipped, best = np.clip(center, lower, upper), projected_gradient(p, g, lower, upper, 3000)[-1]
        gap = np.max(np.abs(best - solve_osqp(p, g, lower, upper)))
        rows.append(f"| {condition:g} | ({clipped[0]:.2f}, {clipped[1]:.2f}) | ({best[0]:.2f}, {best[1]:.2f}) "
                    f"| {excess(clipped) / excess(best):.2f} | {gap:.0e} |")
    return ["| cond(P) | 잘라낸 해 | QP 해 | 비용 비율 (잘라낸 해 / QP 해) | OSQP와의 차이 |",
            "| ---: | ---: | ---: | ---: | ---: |", *rows]


def convergence_experiment():
    rows = []
    fig, ax = plt.subplots(figsize=(7, 4))
    for condition, color in [(3.0, GREEN), (10.0, BLUE), (100.0, RED)]:
        p, g = problem(condition)
        iterates = projected_gradient(p, g, np.full(2, -np.inf), np.full(2, np.inf), 200)
        error = np.linalg.norm(iterates - np.linalg.solve(p, -g), axis=1)
        window = (error > 1e-10 * error[0])
        last = np.nonzero(window)[0][-1]
        measured = (error[last] / error[0]) ** (1.0 / last)
        rows.append(f"| {condition:g} | {(condition - 1) / (condition + 1):.3f} | {measured:.3f} |")
        ax.semilogy(error[:last + 1], color=color, label=f"cond(P) = {condition:g}")
    ax.set(xlabel="iteration", ylabel="distance to optimum", title="Gradient descent convergence", ylim=(1e-10, 10))
    save(fig, "convergence.png")
    return ["| cond(P) | 예측 수렴 비율 상한 | 측정 평균 비율 |", "| ---: | ---: | ---: |", *rows]


def animation():
    """Projected gradient descent walks along the box edge to an answer that clipping misses."""
    p, g = problem(10.0)
    center, one = np.linalg.solve(p, -g), np.ones(2)
    steps = projected_gradient(p, g, -one, one, 60)
    clipped = np.clip(center, -one, one)
    u = np.stack(np.meshgrid(np.linspace(-1.6, 2.6, 200), np.linspace(-1.6, 2.0, 200)), axis=-1) - center
    cost = lambda point: 0.5 * (point - center) @ p @ (point - center)
    levels = np.sort([*(cost(clipped) * np.array([0.03, 0.12, 0.3, 2.0, 4.0, 8.0])), cost(steps[-1]), cost(clipped)])
    fig, ax = plt.subplots(figsize=(6.4, 5.4))
    ax.contour(u[..., 0] + center[0], u[..., 1] + center[1], 0.5 * np.einsum("...i,ij,...j", u, p, u), levels,
               colors="#9CA3AF", linewidths=0.8)
    ax.fill([-1, 1, 1, -1], [-1, -1, 1, 1], color="#DBEAFE", zorder=0)
    ax.plot(*center, "o", color=ORANGE, label="unconstrained optimum")
    ax.plot(*clipped, "s", color=RED, label=f"clipped, cost {cost(clipped):.2f}")
    trail, = ax.plot([], [], "o-", color=GREEN, markersize=4, label=f"projected gradient, final cost {cost(steps[-1]):.2f}")
    ax.set(xlabel="$u_1$", ylabel="$u_2$", aspect="equal")
    ax.legend(loc="lower left")

    def draw(k):
        trail.set_data(*steps[:k + 1].T)
        ax.set_title(f"iteration {min(k, len(steps) - 1)}, cost {cost(steps[min(k, len(steps) - 1)]):.2f}")

    save_gif(fig, draw, range(30), RESULTS / "animation.gif", fps=4)


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 조건수와 최소제곱 오차", "", *conditioning_experiment(), "",
              "## 잘라내기와 QP", "", *clipping_experiment(), "",
              "## 경사하강법의 수렴 비율", "", *convergence_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
