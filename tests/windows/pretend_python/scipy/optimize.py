import numpy as np

SMALLEST = np.finfo(float).eps


class Found:
    def __init__(self, x, fun, cost, success):
        self.x, self.fun, self.cost, self.success = x, fun, cost, success


def jacobian(fun, x, at_x):
    steps = np.sqrt(SMALLEST) * np.where(x >= 0, 1.0, -1.0) * np.maximum(1.0, np.abs(x))
    columns = []
    for i, step in enumerate(steps):
        moved = x.copy()
        moved[i] += step
        columns.append((fun(moved) - at_x) / (moved[i] - x[i]))
    return np.array(columns).T


def step_within(radius, uf, s, v, rows, alpha):
    suf = s * uf

    def excess(at):
        size = np.linalg.norm(suf / (s ** 2 + at))
        return size - radius, -np.sum(suf ** 2 / (s ** 2 + at) ** 3) / size

    has_full_rank = rows >= len(s) and s[-1] > SMALLEST * rows * s[0]
    if has_full_rank:
        step = -v @ (uf / s)
        if np.linalg.norm(step) <= radius: return step, 0.0
    high = np.linalg.norm(suf) / radius
    low = 0.0
    if has_full_rank:
        phi, slope = excess(0.0)
        low = -phi / slope
    between = lambda: max(0.001 * high, (low * high) ** 0.5)
    if not has_full_rank and alpha == 0: alpha = between()
    for _ in range(10):
        if alpha < low or alpha > high: alpha = between()
        phi, slope = excess(alpha)
        if phi < 0: high = alpha
        ratio = phi / slope
        low = max(low, alpha - ratio)
        alpha -= (phi + radius) * ratio / radius
        if abs(phi) < 0.01 * radius: break
    step = -v @ (suf / (s ** 2 + alpha))
    return step * radius / np.linalg.norm(step), alpha


# Step for step as SciPy without bounds: another way can end in another pose of the arm that also fits, and tests then fail.
def least_squares(fun, x0, x_scale=1.0, ftol=1e-8, xtol=1e-8, gtol=1e-8):
    of = lambda x: np.atleast_1d(np.asarray(fun(x), float))
    x = np.array(x0, float)
    scale = np.broadcast_to(np.asarray(x_scale, float), x.shape)
    f = of(x)
    cost, tries, most_tries = 0.5 * f @ f, 1, 100 * len(x)
    radius, alpha, ended = np.linalg.norm(x / scale) or 1.0, 0.0, False
    while not ended and tries < most_tries:
        slopes = jacobian(of, x, f)
        gradient = slopes.T @ f
        if np.abs(gradient).max() < gtol: return Found(x, f, cost, True)
        scaled = slopes * scale
        u, s, vt = np.linalg.svd(scaled, full_matrices=False)
        gain = -1.0
        while gain <= 0 and tries < most_tries:
            step, alpha = step_within(radius, u.T @ f, s, vt.T, len(f), alpha)
            foreseen = -(0.5 * np.sum((scaled @ step) ** 2) + (scale * gradient) @ step)
            moved = x + scale * step
            there = of(moved)
            tries += 1
            size = np.linalg.norm(step)
            if not np.all(np.isfinite(there)):
                radius = 0.25 * size
                continue
            gain = cost - 0.5 * there @ there
            ratio = gain / foreseen if foreseen > 0 else float(foreseen == gain == 0)
            before = radius
            if ratio < 0.25: radius = 0.25 * size
            elif ratio > 0.75 and size > 0.95 * radius: radius *= 2
            ended = (gain < ftol * cost and ratio > 0.25) or np.linalg.norm(scale * step) < xtol * (xtol + np.linalg.norm(x))
            if ended: break
            alpha *= before / radius
        if gain > 0: x, f, cost = moved, there, 0.5 * there @ there
    return Found(x, f, cost, bool(ended))
