"""SAILWINT predicted MPC route visualization interface."""

import math

from coordinate_transform import LocalCoordinateFrame


def extract_predicted_route(state, frame):
    """Convert remaining MPC route into geographic coordinates."""

    if state is None:
        return []

    if state["status"] not in ("RUNNING", "PAUSED"):
        return []

    targets = state.get("targets", ())

    if not targets:
        return []

    local_points = [state["position"], *targets]

    route = []

    for x, y in local_points:

        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("Invalid MPC route coordinates")

        latitude, longitude = frame.local_to_gps(x, y)

        if not -90 <= latitude <= 90:
            raise ValueError("Invalid geographic latitude")

        route.append({
            "latitude": latitude,
            "longitude": longitude
        })

    return route


def run_tests():

    frame = LocalCoordinateFrame(
        origin_latitude=54.1800,
        origin_longitude=12.0900
    )

    state = {
        "status": "RUNNING",
        "position": (0.0, 0.0),
        "targets": (
            (3500.0, 500.0),
            (4000.0, 3000.0)
        ),
        "solves": 1
    }

    print("SAILWINT MPC ROUTE VISUALIZATION")
    print("=" * 65)

    # Test 1: Initial predicted route

    route = extract_predicted_route(state, frame)

    assert len(route) == 3

    print("\nINITIAL PREDICTED ROUTE")

    for index, point in enumerate(route):

        print(
            f"Point {index}: "
            f"{point['latitude']:.8f}, "
            f"{point['longitude']:.8f}"
        )

    print("Initial route extraction: PASSED")

    # Test 2: Coordinate consistency

    expected = [
        state["position"],
        *state["targets"]
    ]

    for point, local in zip(route, expected):

        recovered = frame.gps_to_local(
            point["latitude"],
            point["longitude"]
        )

        assert math.dist(recovered, local) < 1e-6

    print("Coordinate consistency: PASSED")

    # Test 3: MPC replanning

    state["position"] = (1000.0, 200.0)

    state["targets"] = (
        (4000.0, 1500.0),
        (4000.0, 3000.0)
    )

    state["solves"] = 2

    updated_route = extract_predicted_route(
        state, frame
    )

    assert updated_route != route
    assert len(updated_route) == 3
    assert updated_route[-1] == route[-1]

    print("\nUPDATED MPC ROUTE")

    for index, point in enumerate(updated_route):

        print(
            f"Point {index}: "
            f"{point['latitude']:.8f}, "
            f"{point['longitude']:.8f}"
        )

    print("Dynamic route update: PASSED")

    # Test 4: Paused mission

    state["status"] = "PAUSED"

    assert extract_predicted_route(
        state, frame
    ) == updated_route

    print("Paused route preservation: PASSED")

    # Test 5: Terminal mission states

    for status in (
        "SUCCESS",
        "FAILED",
        "ABORTED",
        "IDLE"
    ):

        state["status"] = status

        assert extract_predicted_route(
            state, frame
        ) == []

        print(f"Route clearing ({status}): PASSED")

    # Test 6: Missing mission

    assert extract_predicted_route(None, frame) == []

    print("Missing mission handling: PASSED")

    # Test 7: Missing targets

    state["status"] = "RUNNING"
    state["targets"] = ()

    assert extract_predicted_route(
        state, frame
    ) == []

    print("Empty target handling: PASSED")

    print("\n" + "=" * 65)
    print("ALL MPC ROUTE EXTRACTION TESTS PASSED")


if __name__ == "__main__":

    run_tests()