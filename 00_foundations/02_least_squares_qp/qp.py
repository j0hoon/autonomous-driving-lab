import numpy as np


def normal_equations(a, b):
    return np.linalg.solve(a.T @ a, a.T @ b)


def qr_least_squares(a, b):
    q, r = np.linalg.qr(a)
    return np.linalg.solve(r, q.T @ b)


def projected_gradient(p, g, lower, upper, iterations=200):
    """Minimise 0.5 u'Pu + g'u inside a box. Returns every iterate."""
    eigenvalues = np.linalg.eigvalsh(p)
    step = 2.0 / (eigenvalues[0] + eigenvalues[-1])
    u = np.clip(np.zeros(len(g)), lower, upper)
    iterates = [u]
    for _ in range(iterations):
        u = np.clip(u - step * (p @ u + g), lower, upper)
        iterates.append(u)
    return np.array(iterates)
