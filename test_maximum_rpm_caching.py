from itertools import product
from time import perf_counter
from random import Random
from dataclasses import replace

from propeller_model import PARAMETERS

from propeller_model_v3 import (
    calculate_maximum_rpm as original_maximum,
    solve_propeller_rpm as original_solve,
)

from propeller_model_v4 import (
    calculate_maximum_rpm as cached_maximum,
    solve_propeller_rpm as cached_solve,
)

from steady_state_optimizer_v3 import (
    optimize_trim as original_trim,
)

from steady_state_optimizer_v4 import (
    optimize_trim as cached_trim,
)


def test_propeller():

    rng = Random(42)

    configurations = (
        PARAMETERS,
        replace(PARAMETERS, diameter_m=0.30),
        replace(PARAMETERS, rated_electrical_power_w=800),
    )

    speeds = [i / 100 for i in range(1001)]

    cached_maximum.cache_clear()

    checked = 0

    for p in configurations:

        for u in speeds:

            expected = original_maximum(u, p)
            actual = cached_maximum(u, p)

            assert expected == actual, (
                u, p, expected, actual
            )

            checked += 1

    print(
        f"Maximum RPM: {checked} "
        "exact comparisons PASSED"
    )

    cases = list(product(
        (0, 0.1, 0.5, 1, 2, 3, 5, 10, 20),
        (0, 1e-6, 1, 25, 50, 100, 200, 10000),
    ))

    cases += [
        (
            rng.uniform(0, 5),
            rng.uniform(0, 300),
        )
        for _ in range(5000)
    ]

    def evaluate(fn, thrust, speed, parameters):

        try:
            return ("OK", fn(thrust, speed, parameters))

        except RuntimeError as error:
            return ("ERROR", str(error))

    checked = 0

    for p in configurations:

        for u, t in cases:

            a = evaluate(original_solve, t, u, p)
            b = evaluate(cached_solve, t, u, p)

            assert a == b, (u, t, p, a, b)

            checked += 1

    print(
        f"Inverse propeller: {checked} "
        "exact comparisons PASSED"
    )

    for invalid in (-1.0, float("nan"), float("inf")):

        try:
            cached_maximum(invalid)

        except ValueError:
            pass

        else:
            raise AssertionError("Invalid speed accepted")

    print("Invalid input rejection: PASSED")


def test_trim():

    cases = list(product(
        (0, 90, 180, 270),
        (0.5, 1.0, 2.0),
        (0, 3, 8, 14, 25),
        (0, 270),
        (0, 80, 100),
    ))

    def run(fn):

        start = perf_counter()

        results = [
            fn(
                course, speed, wind, direction,
                initial_soc=soc,
                duration_s=60,
            )
            for course, speed, wind, direction, soc
            in cases
        ]

        return results, perf_counter() - start

    print("Running shared turbine optimizer...", flush=True)

    original, old_time = run(original_trim)

    cached_maximum.cache_clear()

    print("Running cached trim optimizer...", flush=True)

    optimized, new_time = run(cached_trim)

    for case, a, b in zip(cases, original, optimized):

        assert a == b, (
            "Trim mismatch", case, a, b
        )

    info = cached_maximum.cache_info()

    total = info.hits + info.misses

    print(f"Trim regression: {len(cases)} cases PASSED")

    print("Cache hits:", info.hits)
    print("Cache misses:", info.misses)
    print("Cache size:", info.currsize)

    print(
        f"Cache hit rate: "
        f"{100 * info.hits / max(1, total):.2f}%"
    )

    print(f"Original runtime: {old_time:.6f} s")
    print(f"Cached runtime:   {new_time:.6f} s")
    print(f"Speedup: {old_time/new_time:.3f}x")

    print(
        f"Runtime reduction: "
        f"{100*(1-new_time/old_time):.2f}%"
    )

    print("All trim results exactly identical")


if __name__ == "__main__":

    test_propeller()
    test_trim()

    print("ALL MAXIMUM RPM CACHING TESTS PASSED")
