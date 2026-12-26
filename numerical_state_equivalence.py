
"""Simulation-only numerical state equivalence."""

import math

ABS_TOL = 1e-10


def close(a, b):
    if a is None or b is None:
        return a is None and b is None

    return (
        math.isfinite(a)
        and math.isfinite(b)
        and math.isclose(
            a, b,
            rel_tol=0.0,
            abs_tol=ABS_TOL
        )
    )


def equivalent_signatures(actual, expected):

    if len(actual) != 8 or len(expected) != 8:
        return False

    # Discrete mission information must match exactly.
    if actual[3:7] != expected[3:7]:
        return False

    # Physical vessel state.
    a, p = actual[0], expected[0]

    for name in ("x", "y", "heading", "u", "v", "r"):
        if not close(getattr(a, name), getattr(p, name)):
            return False

    # Simulation clock and battery energy.
    if not close(actual[1], expected[1]):
        return False

    if not close(actual[2], expected[2]):
        return False

    # Guidance and controller memory.
    ga, gp = actual[7], expected[7]

    if ga is None or gp is None:
        return ga is None and gp is None

    if len(ga) != 4 or len(gp) != 4:
        return False

    return all(close(a, p) for a, p in zip(ga, gp))
