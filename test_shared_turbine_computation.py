from itertools import product
from time import perf_counter
from random import Random
from dataclasses import replace

from sailwint_parameters import PARAMETERS

from turbine_aerodynamics import (
    calculate_turbine_aerodynamics,
    TURBINE_1_POSITION,
    TURBINE_2_POSITION,
)

from turbine_aerodynamics_v2 import (
    calculate_shared_rotor_options,
)

from steady_state_optimizer_optimized import (
    optimize_trim as original_trim,
)

from steady_state_optimizer_v3 import (
    optimize_trim as shared_trim,
)


OFFSETS = (-60, -30, 0, 30, 60)


def test_aerodynamics():

    rng = Random(42)

    cases = list(product(
        (0, 2, 2.999999, 3, 5, 8, 14,
         20, 24.999999, 25, 30),
        (-180, -135, -90, -45, 0,
         45, 90, 135, 180),
    ))

    cases += [
        (
            rng.uniform(0, 30),
            rng.uniform(-360, 360),
        )
        for _ in range(1000)
    ]

    configurations = (
        PARAMETERS,
        replace(PARAMETERS, rotor_diameter_m=1.8),
    )

    checked = 0

    for parameters in configurations:

        for aw, beta in cases:

            left, right = calculate_shared_rotor_options(
                aw, beta, OFFSETS, parameters
            )

            for i, offset in enumerate(OFFSETS):

                original_left = (
                    calculate_turbine_aerodynamics(
                        aw, beta, beta + offset,
                        TURBINE_1_POSITION,
                        parameters,
                    )
                )

                original_right = (
                    calculate_turbine_aerodynamics(
                        aw, beta, beta + offset,
                        TURBINE_2_POSITION,
                        parameters,
                    )
                )

                assert original_left == left[i], (
                    aw, beta, offset, "LEFT"
                )

                assert original_right == right[i], (
                    aw, beta, offset, "RIGHT"
                )

                assert left[i] is not right[i]

                checked += 2

    print(
        f"Aerodynamic regression: "
        f"{checked} exact comparisons PASSED"
    )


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
                course,
                speed,
                wind,
                direction,
                initial_soc=soc,
                duration_s=60,
            )
            for course, speed, wind, direction, soc
            in cases
        ]

        return results, perf_counter() - start

    print("Running original optimizer...", flush=True)

    original, old_time = run(original_trim)

    print("Running shared optimizer...", flush=True)

    optimized, new_time = run(shared_trim)

    for case, a, b in zip(cases, original, optimized):

        assert a == b, (
            "Trim mismatch",
            case,
            a,
            b,
        )

    print(f"Trim regression: {len(cases)} cases PASSED")

    feasible = sum(r is not None for r in original)

    print("Feasible operating points:", feasible)
    print("Infeasible operating points:", len(cases)-feasible)

    print(f"Original runtime: {old_time:.6f} s")
    print(f"Shared runtime:   {new_time:.6f} s")

    print(f"Speedup: {old_time/new_time:.3f}x")

    print(
        f"Runtime reduction: "
        f"{100*(1-new_time/old_time):.2f}%"
    )

    print("All trim results exactly identical")


if __name__ == "__main__":

    test_aerodynamics()
    test_trim()

    print("ALL SHARED TURBINE COMPUTATION TESTS PASSED")
