
from dataclasses import replace
from coupled_vessel_model_advanced import VesselState
from numerical_state_equivalence import equivalent_signatures

base = (
    VesselState(x=10., y=20., heading=280., u=.5),
    75.,
    800.,
    (),
    0,
    (),
    "RUNNING",
    (54., 283., 76., 7.43)
)


def changed(index, value):
    result = list(base)
    result[index] = value
    return tuple(result)


def check(name, condition):
    assert condition, name
    print(name + ": PASSED")


check("Exact equality",
      equivalent_signatures(base, base))

check("Floating-point position difference",
      equivalent_signatures(
          base,
          changed(0, replace(base[0], x=10.+1e-14))
      ))

check("Floating-point integral difference",
      equivalent_signatures(
          base,
          changed(7, (54., 283., 76., 7.43+1e-14))
      ))

check("Physical position mismatch rejected",
      not equivalent_signatures(
          base,
          changed(0, replace(base[0], x=10.+.000194))
      ))

check("Physical velocity mismatch rejected",
      not equivalent_signatures(
          base,
          changed(0, replace(base[0], u=.50001))
      ))

check("Late activation rejected",
      not equivalent_signatures(base, changed(1, 75.1)))

check("Battery mismatch rejected",
      not equivalent_signatures(base, changed(2, 800.001)))

check("Route mismatch rejected",
      not equivalent_signatures(base, changed(3, ("other",))))

check("Waypoint index mismatch rejected",
      not equivalent_signatures(base, changed(4, 1)))

check("Arrival mismatch rejected",
      not equivalent_signatures(base, changed(5, ((0, 120),))))

check("Mission status mismatch rejected",
      not equivalent_signatures(base, changed(6, "SUCCESS")))

check("Missing guidance rejected",
      not equivalent_signatures(base, changed(7, None)))

check("Missing controller memory rejected",
      not equivalent_signatures(
          base,
          changed(7, (54., 283., 76., None))
      ))

check("Nonfinite state rejected",
      not equivalent_signatures(
          base,
          changed(0, replace(base[0], x=float("nan")))
      ))

check("Controller refresh mismatch rejected",
      not equivalent_signatures(
          base,
          changed(7, (54., 283., 76.01, 7.43))
      ))

print("ALL NUMERICAL EQUIVALENCE TESTS PASSED")
