
"""SAILWINT local geographic coordinate transformation."""

import math

EARTH_RADIUS = 6371000.0


class LocalCoordinateFrame:

    def __init__(self, origin_latitude, origin_longitude):

        if not -89.0 < origin_latitude < 89.0:
            raise ValueError("Unsupported origin latitude")

        if not -180.0 <= origin_longitude <= 180.0:
            raise ValueError("Invalid origin longitude")

        self.origin_latitude = origin_latitude
        self.origin_longitude = origin_longitude

        self.lat0 = math.radians(origin_latitude)
        self.lon0 = math.radians(origin_longitude)

        self.cos_lat0 = math.cos(self.lat0)

    def gps_to_local(self, latitude, longitude):

        lat = math.radians(latitude)
        lon = math.radians(longitude)

        delta_lat = lat - self.lat0

        delta_lon = (
            (lon - self.lon0 + math.pi)
            % (2 * math.pi)
        ) - math.pi

        x = (
            EARTH_RADIUS
            * self.cos_lat0
            * delta_lon
        )

        y = EARTH_RADIUS * delta_lat

        return x, y

    def local_to_gps(self, x, y):

        lat = self.lat0 + y / EARTH_RADIUS

        lon = self.lon0 + x / (
            EARTH_RADIUS * self.cos_lat0
        )

        latitude = math.degrees(lat)

        longitude = (
            (math.degrees(lon) + 180) % 360
        ) - 180

        return latitude, longitude


def run_tests():

    frame = LocalCoordinateFrame(
        origin_latitude=54.1800,
        origin_longitude=12.0900
    )

    test_points = [
        ("Origin", 0.0, 0.0),
        ("East", 1000.0, 0.0),
        ("North", 0.0, 1000.0),
        ("West", -1000.0, 0.0),
        ("South", 0.0, -1000.0),
        ("MPC destination", 4000.0, 3000.0),
    ]

    print("SAILWINT COORDINATE TRANSFORMATION")
    print("=" * 75)

    for name, x, y in test_points:

        latitude, longitude = frame.local_to_gps(x, y)

        recovered_x, recovered_y = frame.gps_to_local(
            latitude, longitude
        )

        error = math.hypot(
            recovered_x - x,
            recovered_y - y
        )

        print(f"\n{name}")
        print(f"Local: ({x:.2f}, {y:.2f}) m")
        print(f"GPS: ({latitude:.8f}, {longitude:.8f})")
        print(f"Round-trip error: {error:.10f} m")

        assert error < 1e-6

        print("TEST: PASSED")

    print("\n" + "=" * 75)
    print("ALL COORDINATE TESTS PASSED")


if __name__ == "__main__":

    run_tests()
