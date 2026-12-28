import json
import os
import socket
import time

from copy import deepcopy
from pathlib import Path

from advanced_route_publisher import AdvancedRoutePublisher
from mpc_route_transmitter import MPCRouteTransmitter
from coordinate_transform import LocalCoordinateFrame


passed = 0
groups = 0
packets = []
latencies = []


def check(condition, label):
    global passed

    if not condition:
        raise AssertionError(label)

    passed += 1
    print(f"PASS | {label}", flush=True)


def group(label):
    global groups

    groups += 1
    print(f"\nEXPERIMENT {groups} | {label}")


class Clock:

    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class ControlledTransmitter:

    def __init__(self, real):

        self.real = real
        self.fail_next = False

    def publish(self, state, frame):

        if self.fail_next:

            self.fail_next = False
            return False

        return self.real.publish(state, frame)

    def close(self):
        self.real.close()


clock = Clock()

receiver = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM,
)

receiver.bind(("127.0.0.1", 0))
receiver.settimeout(1.0)

real = MPCRouteTransmitter(
    port=receiver.getsockname()[1],
)

transport = ControlledTransmitter(real)

publisher = AdvancedRoutePublisher(
    clock=clock,
    interval=0.5,
    transmitter=transport,
)

origin = (54.18, 12.09)

state = {
    "simulation_only": True,
    "status": "RUNNING",
    "mission_version": 1,
    "route_activations": 0,
    "waypoint_index": 0,
    "waypoint_count": 2,
    "time_s": 0.0,
    "vessel": {"x": 0.0, "y": 0.0},
    "remaining_route": [
        [0.0, 16.67923899614521],
        [9.761370407503621, 61.15720965441862],
    ],
}


def receive():

    raw, address = receiver.recvfrom(65535)

    packet = json.loads(raw.decode("utf-8"))

    check(address[0] == "127.0.0.1", "Loopback sender")

    check(len(raw) <= 8192, "Packet size bounded")

    check(packet["version"] == 1, "Protocol v1 preserved")

    check(
        packet["type"] == "SAILWINT_MPC_ROUTE",
        "Legacy message type preserved",
    )

    check(
        packet["simulation_only"] is True,
        "Simulation-only packet",
    )

    check(
        packet["sequence"] == len(packets) + 1,
        "Contiguous packet sequence",
    )

    if packets:

        check(
            packet["session_id"] == packets[0]["session_id"],
            "Transmitter session preserved",
        )

    packets.append(packet)

    return packet


def quiet():

    receiver.settimeout(0.03)

    try:
        receiver.recvfrom(65535)
    except socket.timeout:
        check(True, "No unexpected UDP packet")
    else:
        raise AssertionError("Unexpected UDP packet")
    finally:
        receiver.settimeout(1.0)


def update(snapshot, expected, generation=7, home=origin):

    before = deepcopy(snapshot)

    result = publisher.update(
        snapshot,
        generation,
        home,
    )

    check(
        result == expected,
        f"Publication result {expected}: got {result}",
    )

    check(
        snapshot == before,
        "Numerical snapshot unchanged",
    )


def publish(snapshot, generation=7, home=origin):

    start = time.perf_counter()

    update(
        snapshot,
        "PUBLISHED",
        generation,
        home,
    )

    packet = receive()

    latencies.append(
        (time.perf_counter() - start) * 1000
    )

    return packet


try:

    group("Initial route publication")

    first = publish(state)

    check(len(first["route"]) == 3, "Initial route geometry")

    check(first["status"] == "RUNNING", "Initial status")

    check(not real.socket.getblocking(), "Non-blocking socket")

    frame = LocalCoordinateFrame(*origin)

    expected_points = [
        (0.0, 0.0),
        *state["remaining_route"],
    ]

    for point, expected in zip(first["route"], expected_points):

        xy = frame.gps_to_local(
            point["latitude"],
            point["longitude"],
        )

        check(
            abs(xy[0] - expected[0]) < 1e-6,
            "East coordinate preserved",
        )

        check(
            abs(xy[1] - expected[1]) < 1e-6,
            "North coordinate preserved",
        )

    group("Rate limiting during vessel movement")

    moving = deepcopy(state)

    for i in range(1, 5):

        clock.advance(0.1)

        moving["time_s"] = i * 0.1
        moving["vessel"]["y"] = i * 0.1

        update(moving, "SUPPRESSED")
        quiet()

    clock.advance(0.11)

    moving["time_s"] = 0.5
    moving["vessel"]["y"] = 0.5

    second = publish(moving)

    check(
        second["route"] != first["route"],
        "Ordinary movement updates geometry",
    )

    check(
        publisher.get_diagnostics()["route_activations"] == 0,
        "Movement does not invent activation",
    )

    group("Immediate accepted route update")

    activated = deepcopy(moving)

    activated["mission_version"] = 2
    activated["route_activations"] = 1

    activated["remaining_route"].insert(
        1, [4.0, 30.0]
    )

    third = publish(activated)

    check(len(third["route"]) == 4, "New route point visible")

    check(
        third["route"][-1] == first["route"][-1],
        "Final mandatory destination preserved",
    )

    group("Pending candidate exclusion")

    pending = deepcopy(activated)

    pending["candidate_pending"] = True

    pending["candidate_route"] = [[999.0, 999.0]]

    update(pending, "SUPPRESSED")
    quiet()

    clock.advance(0.51)

    fourth = publish(pending)

    check(
        fourth["route"] == third["route"],
        "Pending candidate does not change route",
    )

    group("Waypoint progress and revision")

    progress = deepcopy(activated)

    progress["waypoint_index"] = 1

    progress["remaining_route"].pop(0)

    progress["time_s"] = 25.0

    progress["vessel"]["y"] = 17.0

    fifth = publish(progress)

    check(len(fifth["route"]) == 3, "Reached target removed")

    revised = deepcopy(progress)

    revised["mission_version"] = 3

    sixth = publish(revised)

    check(
        sixth["route"] == fifth["route"],
        "Revision alone preserves geometry",
    )

    check(
        publisher.get_diagnostics()["route_activations"] == 1,
        "Revision does not invent activation",
    )

    group("Immediate PAUSE and RESUME")

    paused = deepcopy(revised)

    paused["status"] = "PAUSED"

    seventh = publish(paused)

    check(seventh["status"] == "PAUSED", "PAUSE transmitted")

    check(
        seventh["route"] == sixth["route"],
        "Paused geometry retained",
    )

    eighth = publish(revised)

    check(eighth["status"] == "RUNNING", "RESUME transmitted")

    check(
        eighth["route"] == seventh["route"],
        "Resumed geometry retained",
    )

    group("Stale snapshot rejection")

    for key in (
        "time_s",
        "mission_version",
        "route_activations",
        "waypoint_index",
    ):

        stale = deepcopy(revised)

        stale[key] -= 1

        update(stale, "STALE")
        quiet()

    update(revised, "STALE", generation=6)
    quiet()

    group("Invalid input rejection")

    invalid = deepcopy(revised)

    invalid["simulation_only"] = False

    update(invalid, "INVALID")
    quiet()

    update(revised, "INVALID", home=None)
    quiet()

    update(revised, "INVALID", home=(54.19, 12.09))
    quiet()

    invalid = deepcopy(revised)

    invalid["remaining_route"] = [[float("inf"), 0.0]]

    result = publisher.update(invalid, 7, origin)

    check(result == "INVALID", "Nonfinite route rejected")
    quiet()

    group("Publication failure and retry")

    changed = deepcopy(revised)

    changed["mission_version"] = 4

    transport.fail_next = True

    update(changed, "FAILED")
    quiet()

    check(
        publisher.last_published.mission_version == 3,
        "Failed send does not advance published revision",
    )

    ninth = publish(changed)

    check(
        publisher.last_published.mission_version == 4,
        "Retry advances published revision",
    )

    check(
        ninth["route"] == eighth["route"],
        "Retry preserves correct geometry",
    )

    group("Terminal clearing and periodic refresh")

    terminal = {
        "simulation_only": True,
        "status": "ABORTED",
    }

    cleared = publish(terminal)

    check(cleared["route"] == [], "ABORT clears route")

    update(terminal, "SUPPRESSED")
    quiet()

    clock.advance(0.51)

    repeated = publish(terminal)

    check(
        repeated["route"] == [],
        "Periodic clear refresh",
    )

    group("Mission replacement and origin isolation")

    new_origin = (54.20, 12.10)

    transport.fail_next = True

    update(
        state,
        "FAILED",
        generation=8,
        home=new_origin,
    )

    quiet()

    check(
        publisher.generation == 7,
        "Failed generation clear does not advance generation",
    )

    update(
        state,
        "PUBLISHED",
        generation=8,
        home=new_origin,
    )

    boundary = receive()
    replacement = receive()

    check(
        boundary["route"] == [],
        "Previous generation explicitly cleared",
    )

    check(
        replacement["route"] != first["route"],
        "Replacement uses new coordinate origin",
    )

    check(
        abs(
            replacement["route"][0]["latitude"]
            - new_origin[0]
        ) < 1e-10,
        "Replacement latitude correct",
    )

    check(
        abs(
            replacement["route"][0]["longitude"]
            - new_origin[1]
        ) < 1e-10,
        "Replacement longitude correct",
    )

    update(revised, "STALE", generation=7)
    quiet()

    group("Diagnostics and resource cleanup")

    diagnostics = publisher.get_diagnostics()

    check(diagnostics["generation"] == 8, "Current generation")

    check(diagnostics["failures"] == 2, "Two injected failures")

    check(
        diagnostics["stale_rejections"] == 6,
        "Six stale snapshots rejected",
    )

    check(
        diagnostics["invalid_rejections"] == 4,
        "Four invalid snapshots rejected",
    )

    check(
        diagnostics["generation_clears"] == 1,
        "One successful generation boundary clear",
    )

    check(
        diagnostics["attempts"]
        == diagnostics["published"] + diagnostics["failures"],
        "Publication accounting consistent",
    )

    check(
        diagnostics["published"] == len(packets),
        "Successful publications match received packets",
    )

    publisher.close()

    shutdown = receive()

    check(shutdown["route"] == [], "Shutdown clears route")

    check(publisher.closed, "Publisher closed")

    check(real.closed, "Transmitter closed")

    check(real.socket.fileno() == -1, "Socket released")

    publisher.close()
    quiet()

    update(state, "CLOSED", generation=8, home=new_origin)
    quiet()

    receiver.close()

    check(receiver.fileno() == -1, "Receiver released")

    check(groups == 12, "All twelve groups executed")

finally:

    publisher.close()
    receiver.close()


metrics = {
    "stage": "F5.4A",
    "experiment_groups": groups,
    "passed_assertions": passed,
    "packets_received": len(packets),
    "nominal_publication_hz": 2.0,
    "mean_publish_receive_ms": sum(latencies) / len(latencies),
    "maximum_publish_receive_ms": max(latencies),
    "diagnostics": publisher.get_diagnostics(),
    "synthetic_snapshots": True,
    "injected_send_failures": 2,
    "actual_mpc_activation_tested": False,
    "actual_qgc_tested": False,
}

output = Path(os.environ["SAILWINT_PUBLISHER_EVIDENCE"])

(output / "publisher_metrics.json").write_text(
    json.dumps(metrics, indent=2),
    encoding="utf-8",
)

(output / "route_packets.json").write_text(
    json.dumps(packets, indent=2),
    encoding="utf-8",
)

print("\n========== PUBLISHER METRICS ==========")
print(json.dumps(metrics, indent=2))

print(f"\nEXPERIMENT GROUPS: {groups} / 12")
print(f"PASSED: {passed} / {passed}")
