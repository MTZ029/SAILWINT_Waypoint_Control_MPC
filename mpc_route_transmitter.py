"""SAILWINT simulation-only MPC route transmitter."""

import json
import socket
import math
import uuid

from coordinate_transform import LocalCoordinateFrame
from mpc_route_visualizer import extract_predicted_route


ROUTE_HOST = "127.0.0.1"
ROUTE_PORT = 14560


class MPCRouteTransmitter:

    def __init__(self, port=ROUTE_PORT):

        self.address = (ROUTE_HOST, port)

        self.socket = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        self.socket.setblocking(False)

        self.session_id = uuid.uuid4().hex
        self.sequence = 0
        self.closed = False

    def publish(self, state, frame):

        if self.closed:
            return False

        try:

            route = (
                extract_predicted_route(state, frame)
                if state is not None and frame is not None
                else []
            )

            for point in route:

                lat = point["latitude"]
                lon = point["longitude"]

                if not (
                    math.isfinite(lat)
                    and math.isfinite(lon)
                    and -90 <= lat <= 90
                    and -180 <= lon <= 180
                ):
                    raise ValueError("Invalid GPS coordinates")

            self.sequence += 1

            message = {
                "type": "SAILWINT_MPC_ROUTE",
                "version": 1,
                "session_id": self.session_id,
                "sequence": self.sequence,
                "simulation_only": True,

                "status": (
                    state.get("status", "IDLE")
                    if state else "IDLE"
                ),

                "time_s": (
                    state.get("time_s", 0.0)
                    if state else 0.0
                ),

                "solves": (
                    state.get("solves", 0)
                    if state else 0
                ),

                "route": route
            }

            payload = json.dumps(
                message,
                allow_nan=False,
                separators=(",", ":")
            ).encode("utf-8")

            if len(payload) > 8192:
                raise ValueError("Route packet too large")

            self.socket.sendto(
                payload,
                self.address
            )

            return True

        except (OSError, ValueError, TypeError, KeyError) as exc:

            print(
                f"MPC ROUTE TX WARNING: {exc}",
                flush=True
            )

            return False

    def clear(self):

        return self.publish(None, None)

    def close(self):

        if not self.closed:

            self.clear()
            self.socket.close()
            self.closed = True


def run_tests():

    print("SAILWINT MPC ROUTE TRANSMITTER")
    print("=" * 65)

    # Temporary local receiver for isolated testing.

    receiver = socket.socket(
        socket.AF_INET,
        socket.SOCK_DGRAM
    )

    receiver.bind(("127.0.0.1", 0))
    receiver.settimeout(2.0)

    test_port = receiver.getsockname()[1]

    transmitter = MPCRouteTransmitter(
        port=test_port
    )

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
        "time_s": 0.0,
        "solves": 1
    }

    def receive_message():

        data, address = receiver.recvfrom(8192)

        assert address[0] == "127.0.0.1"

        return json.loads(
            data.decode("utf-8")
        )

    try:

        # TEST 1: Initial transmission

        assert transmitter.publish(state, frame)

        message = receive_message()

        assert message["type"] == "SAILWINT_MPC_ROUTE"
        assert message["version"] == 1
        assert message["simulation_only"]
        assert message["sequence"] == 1
        assert len(message["route"]) == 3

        print("\nINITIAL UDP MESSAGE")

        print(json.dumps(message, indent=4))

        print("\nInitial route transmission: PASSED")

        # TEST 2: Replanning

        state["position"] = (1000.0, 200.0)

        state["targets"] = (
            (4000.0, 1500.0),
            (4000.0, 3000.0)
        )

        state["time_s"] = 600.0
        state["solves"] = 2

        assert transmitter.publish(state, frame)

        updated = receive_message()

        assert updated["sequence"] == 2
        assert updated["solves"] == 2
        assert updated["time_s"] == 600.0
        assert updated["route"] != message["route"]
        assert updated["session_id"] == message["session_id"]

        print("Dynamic route transmission: PASSED")

        # TEST 3: Paused mission

        state["status"] = "PAUSED"

        assert transmitter.publish(state, frame)

        paused = receive_message()

        assert paused["status"] == "PAUSED"
        assert paused["route"] == updated["route"]

        print("Paused route transmission: PASSED")

        # TEST 4: Mission completion

        state["status"] = "SUCCESS"

        assert transmitter.publish(state, frame)

        completed = receive_message()

        assert completed["status"] == "SUCCESS"
        assert completed["route"] == []

        print("Mission completion clearing: PASSED")

        # TEST 5: Explicit clearing

        assert transmitter.clear()

        cleared = receive_message()

        assert cleared["status"] == "IDLE"
        assert cleared["route"] == []

        print("Explicit route clearing: PASSED")

        # TEST 6: Shutdown

        transmitter.close()

        shutdown = receive_message()

        assert shutdown["route"] == []
        assert transmitter.closed
        assert not transmitter.publish(state, frame)

        print("Transmitter shutdown: PASSED")

    finally:

        transmitter.close()
        receiver.close()

    print("\n" + "=" * 65)

    print("ALL MPC ROUTE TRANSMISSION TESTS PASSED")


if __name__ == "__main__":

    run_tests()