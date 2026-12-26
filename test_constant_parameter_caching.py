from dataclasses import replace
from itertools import product
from time import perf_counter

from sailwint_parameters import (
    PARAMETERS as original_turbine,
)

from sailwint_parameters_v2 import (
    PARAMETERS as cached_turbine,
)

from propeller_model import (
    PARAMETERS as original_propeller,
    calculate_propeller as original_calculation,
)

from propeller_model_cached import (
    PARAMETERS as cached_propeller,
    calculate_propeller as cached_calculation,
)

from wind_turbine_model import calculate_turbine_power
from turbine_aerodynamics import calculate_turbine_aerodynamics


def test_turbine_parameters():

    names = (
        "rotor_area_m2",
        "total_rotor_area_m2",
        "effective_power_coefficient",
        "total_rated_generation_w",
        "total_rated_thruster_power_w",
    )

    count = 0

    for diameter, density, rated in product(
        (1.8, 2.2, 2.6),
        (1.15, 1.225, 1.3),
        (1000, 1500, 2000),
    ):

        changes = dict(
            rotor_diameter_m=diameter,
            air_density=density,
            turbine_rated_power_w=rated,
        )

        a = replace(original_turbine, **changes)
        b = replace(cached_turbine, **changes)

        for name in names:

            assert getattr(a, name) == getattr(b, name)
            assert name in vars(b)

            count += 1

        # Verify replacement does not inherit stale cached values.
        c = replace(b, rotor_diameter_m=diameter + 0.1)

        assert c.rotor_area_m2 != b.rotor_area_m2

    print(f"Turbine properties: {count} exact checks PASSED")


def test_aerodynamics():

    cases = list(product(
        (0, 2, 3, 5, 8, 14, 20, 25, 30),
        range(-180, 181, 15),
        (-60, -30, 0, 30, 60),
    ))

    def run(parameters):

        start = perf_counter()

        results = [
            calculate_turbine_aerodynamics(
                speed, beta, beta + offset,
                (0.5, -0.75),
                parameters,
            )
            for speed, beta, offset in cases
        ]

        return results, perf_counter() - start

    a, _ = run(original_turbine)
    b, _ = run(cached_turbine)

    assert a == b

    print(f"Aerodynamics: {len(cases)} exact checks PASSED")

    start = perf_counter()

    for _ in range(20):
        run(original_turbine)

    old_time = perf_counter() - start

    start = perf_counter()

    for _ in range(20):
        run(cached_turbine)

    new_time = perf_counter() - start

    print(f"Original aerodynamic runtime: {old_time:.6f} s")
    print(f"Cached aerodynamic runtime: {new_time:.6f} s")
    print(f"Aerodynamic speedup: {old_time/new_time:.3f}x")


def test_propeller():

    count = 0

    for motor, electronics in product(
        (0.75, 0.85, 0.95),
        (0.85, 0.95, 0.99),
    ):

        changes = dict(
            motor_efficiency=motor,
            electronics_efficiency=electronics,
        )

        a = replace(original_propeller, **changes)
        b = replace(cached_propeller, **changes)

        assert a.total_efficiency == b.total_efficiency
        assert "total_efficiency" in vars(b)

        for rpm, speed in product(
            (0, 100, 500, 1000, 1500, 2000, 2500),
            (0, 0.5, 1, 2, 3, 5),
        ):

            old = original_calculation(rpm, speed, a)
            new = cached_calculation(rpm, speed, b)

            assert old == new

            count += 1

    print(f"Propulsion: {count} exact checks PASSED")


if __name__ == "__main__":

    test_turbine_parameters()
    test_aerodynamics()
    test_propeller()

    print("ALL CONSTANT PARAMETER CACHING TESTS PASSED")
