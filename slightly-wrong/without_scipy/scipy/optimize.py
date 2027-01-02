from types import SimpleNamespace

import numpy as np

MOST_ROUNDS = 200
NUDGE = 1e-6
LONGEST_STEP = 20
NEGLIGIBLE = 1e-24


def least_squares(errors, first_guess, **_):
    x = np.array(first_guess, dtype=float)
    now = np.array(errors(x))
    for _ in range(MOST_ROUNDS):
        if now @ now < NEGLIGIBLE:
            break
        slopes = np.array([(np.array(errors(x + step)) - now) / NUDGE for step in NUDGE * np.eye(len(x))]).T
        step = -np.linalg.lstsq(slopes, now, rcond=None)[0]
        step *= min(1, LONGEST_STEP / np.abs(step).max()) if step.any() else 1
        while np.abs(step).max() > 1e-11:
            then = np.array(errors(x + step))
            if then @ then < now @ now:
                break
            step = step / 2
        else:
            break
        x, now = x + step, then
    return SimpleNamespace(x=x, cost=float(now @ now) / 2)
