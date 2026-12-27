import os

os.environ["MAVLINK20"] = "1"

import json
import math
import time
import multiprocessing as mp

from pathlib import Path
from statistics import mean

import test_advanced_udp_commands as base

from advanced_qgc_adapter import AdvancedQGCAdapter
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_replacement import MissionReplacementCoordinator
from advanced_mission_protocol import AdvancedMissionReceiver
from advanced_mavlink_commands import AdvancedMAVLinkCommands
from advanced_qgc_communication import AdvancedCommunication

from test_advanced_mavlink_udp import settings

from pymavlink import mavutil


M = base.M
ARM = base.ARM
START = base.START
ACCEPTED = base.ACCEPTED
DENIED = base.DENIED
PROGRESS = base.PROGRESS

check = base.check
group = base.group

EVIDENCE = Path(
    os.environ["SAILWINT_TEST_EVIDENCE"]
)


def save(name, value):

    destination = EVIDENCE / name

    with destination.open(
        "w", encoding="utf-8"
    ) as f:

        json.dump(
            value,
            f,
            indent=2,
            default=str,
        )


def child_pids():

    return {
        p.pid for p in mp.active_children()
        if p.pid is not None
    }


def physical(state):

    vessel = state["vessel"]

    return {
        "status": state["status"],
        "time_s": float(state["time_s"]),
        "x": float(vessel["x"]),
        "y": float(vessel["y"]),
        "heading": float(vessel["heading"]),
        "speed_mps": float(state["speed_mps"]),
        "energy_wh": float(state["energy_wh"]),
        "soc_percent": float(state["soc_percent"]),
        "battery_gain_wh": float(
            state["battery_gain_wh"]
        ),
        "waypoint_index": state["waypoint_index"],
        "waypoint_count": state["waypoint_count"],
    }


class NumericalRig(base.UDPRig):

    def __init__(self):

        self.server = None
        self.client = None
        self.foreign = None
        self.service = None
        self.dispatcher = None

        self.inbox = []
        self.foreign_inbox = []
        self.received_acks = []
        self.discarded_acks = []

        self.step_times = []
        self.preparation_children = set()
        self.execution_children = set()

        self.baseline_children = child_pids()

        self.phase = "INITIALIZATION"

        self.adapter = AdvancedQGCAdapter()

        try:

            self.server = mavutil.mavlink_connection(
                "udpin:127.0.0.1:0",
                source_system=42,
                source_component=1,
            )

            self.client = mavutil.mavlink_connection(
                "udpin:127.0.0.1:0",
                source_system=255,
                source_component=190,
            )

            self.foreign = mavutil.mavlink_connection(
                "udpin:127.0.0.1:0",
                source_system=254,
                source_component=191,
            )

            self.server_address = (
                self.server.port.getsockname()
            )

            for client in (
                self.client,
                self.foreign,
            ):

                client.clients.add(
                    self.server_address
                )

                client.clients_last_alive[
                    self.server_address
                ] = time.time()

            self.dispatcher = AdvancedQGCDispatcher(
                factory=lambda: self.adapter,
                command_timeout=5.0,
            )

            self.coordinator = (
                MissionReplacementCoordinator(
                    self.dispatcher
                )
            )

            self.receiver = AdvancedMissionReceiver(
                self.server,
                self.coordinator,
                settings,
                M,
                upload_timeout=2.0,
            )

            self.handler = AdvancedMAVLinkCommands(
                self.server,
                self.receiver,
                self.coordinator,
                M,
                enable_termination=True,
            )

            self.service = AdvancedCommunication(
                self.server,
                self.receiver,
                self.coordinator,
                command_handler=self.handler,
            )

        except BaseException:

            if self.dispatcher is not None:

                self.dispatcher.submit("close")

                deadline = time.monotonic() + 10

                while (
                    self.dispatcher.busy
                    and time.monotonic() < deadline
                ):

                    self.dispatcher.collect()
                    time.sleep(.01)

            else:

                self.adapter.close()

            for endpoint in (
                self.server,
                self.client,
                self.foreign,
            ):

                if endpoint is not None:
                    endpoint.close()

            raise

    def pump(self):

        started = time.monotonic()

        if not self.service.closed:
            self.service.step()

        elapsed = time.monotonic() - started

        self.step_times.append(elapsed)

        self.drain()

        children = (
            child_pids()
            - self.baseline_children
        )

        if self.phase == "PREPARATION":

            self.preparation_children.update(
                children
            )

        elif self.phase == "EXECUTION":

            self.execution_children.update(
                children
            )

    def wait(self, predicate, label, timeout=5.0):

        if label == "Mission readiness":

            timeout = 120.0

        return super().wait(
            predicate,
            label,
            timeout=timeout,
        )

    def cleanup(self):

        try:

            if self.service is not None:

                check(
                    self.service.shutdown(
                        timeout=15.0,
                        period=.005,
                    ),
                    "Numerical service shutdown confirmed",
                )

                self.drain()

                check(
                    self.service.closed,
                    "Communication service closed",
                )

                check(
                    self.server.port.fileno() == -1,
                    "Server UDP socket released",
                )

                check(
                    self.coordinator.status == "CLOSED",
                    "Coordinator closed",
                )

                check(
                    not self.dispatcher.busy,
                    "Dispatcher operation released",
                )

                check(
                    self.handler.pending_count == 0,
                    "No unresolved command transaction",
                )

                check(
                    not self.handler.armed,
                    "Authorization removed",
                )

                check(
                    self.handler.manager.correlation_errors == 0,
                    "No command correlation errors",
                )

                save(
                    "shutdown_diagnostics.json",
                    self.service.get_diagnostics(),
                )

        finally:

            for endpoint in (
                self.client,
                self.foreign,
            ):

                if endpoint is not None:

                    endpoint.close()

                    check(
                        endpoint.port.fileno() == -1,
                        "Client UDP socket released",
                    )


def main():

    baseline = base.resources()

    samples = []
    probe_latencies = []

    with NumericalRig() as r:

        group("A: Actual numerical backend initialization")

        check(
            type(r.adapter) is AdvancedQGCAdapter,
            "Actual production numerical adapter",
        )

        check(
            r.adapter.preparation_mode == "PROCESS",
            "Multiprocessing preparation enabled",
        )

        check(
            r.coordinator.status == "IDLE",
            "Coordinator initially idle",
        )

        addresses = [
            endpoint.port.getsockname()
            for endpoint in (
                r.server,
                r.client,
                r.foreign,
            )
        ]

        check(
            len(set(addresses)) == 3,
            "Three independent UDP endpoints",
        )

        check(
            all(a[0] == "127.0.0.1" for a in addresses),
            "All endpoints restricted to localhost",
        )

        check(
            str(M.WIRE_PROTOCOL_VERSION) == "2.0",
            "Genuine MAVLink 2 protocol",
        )

        print("UDP ENDPOINTS:", addresses)

        group("B: Genuine mission upload and preparation")

        r.phase = "PREPARATION"

        started = time.monotonic()

        r.upload()

        preparation_seconds = (
            time.monotonic() - started
        )

        check(
            r.coordinator.status == "READY",
            "Numerical preparation reached READY",
        )

        check(
            len(r.preparation_children) >= 1,
            "Actual preparation child process observed",
        )

        check(
            not (
                r.preparation_children
                & child_pids()
            ),
            "Preparation child released after readiness",
        )

        check(
            r.coordinator.get_state()["simulation_only"]
            is True,
            "Simulation-only backend confirmed",
        )

        check(
            r.coordinator.generation == 1,
            "Initial mission generation correct",
        )

        print(
            "PREPARATION CHILDREN:",
            sorted(r.preparation_children),
        )

        print(
            "UPLOAD TO READY S:",
            preparation_seconds,
        )

        group("C: Unauthorized START rejection")

        submitted = r.handler.manager.submitted

        r.send(START)
        r.ack(START, DENIED)

        check(
            r.handler.manager.submitted == submitted,
            "Unauthorized START not submitted",
        )

        check(
            r.coordinator.status == "READY",
            "Numerical mission remains ready",
        )

        check(
            child_pids() == r.baseline_children,
            "Unauthorized START creates no child process",
        )

        group("D: ARM and genuine numerical START")

        r.authorize()

        r.phase = "EXECUTION"

        started = time.monotonic()

        r.send(START)

        r.ack(START, PROGRESS)

        interim_seconds = (
            time.monotonic() - started
        )

        r.ack(START, ACCEPTED)

        final_seconds = (
            time.monotonic() - started
        )

        r.wait(
            lambda: (
                r.coordinator.status == "RUNNING"
                and r.handler.pending_count == 0
            ),
            "Numerical START completion",
        )

        check(
            r.handler.armed,
            "Authorization retained after START",
        )

        check(
            r.handler.manager.submitted == submitted + 1,
            "Exactly one numerical START submitted",
        )

        check(
            r.handler.manager.completed == 1,
            "Exactly one backend command completed",
        )

        check(
            final_seconds >= interim_seconds,
            "Final ACK follows interim ACK",
        )

        initial_state = r.coordinator.get_state()

        initial = physical(initial_state)

        check(
            initial["status"] == "RUNNING",
            "Numerical snapshot confirms RUNNING",
        )

        check(
            initial_state["simulation_only"] is True,
            "Execution remains simulation-only",
        )

        save(
            "initial_running_state.json",
            initial_state,
        )

        print(
            "START INTERIM ACK S:",
            interim_seconds,
        )

        print(
            "START FINAL ACK S:",
            final_seconds,
        )

        group("E: Actual numerical state advancement")

        samples.append(initial)

        target_time = initial["time_s"] + 3.0

        deadline = time.monotonic() + 15.0

        while time.monotonic() < deadline:

            r.pump()

            state = r.coordinator.get_state()

            if state["status"] != "RUNNING":

                raise AssertionError(
                    "Unexpected numerical state: "
                    + str(state)
                )

            sample = physical(state)

            if sample["time_s"] > samples[-1]["time_s"]:

                samples.append(sample)

            if sample["time_s"] >= target_time - 1e-8:

                break

            time.sleep(.005)

        latest = samples[-1]

        check(
            latest["time_s"] >= target_time - 1e-8,
            "At least three simulation seconds advanced",
        )

        check(
            len(samples) >= 10,
            "Multiple distinct numerical states observed",
        )

        check(
            all(
                b["time_s"] > a["time_s"]
                for a, b in zip(samples, samples[1:])
            ),
            "Observed simulation timestamps monotonic",
        )

        displacement = math.hypot(
            latest["x"] - initial["x"],
            latest["y"] - initial["y"],
        )

        check(
            displacement > 0.01,
            "Actual numerical vessel displacement",
        )

        check(
            any(
                s["speed_mps"] > 0.0
                for s in samples
            ),
            "Positive vessel velocity observed",
        )

        check(
            all(
                math.isfinite(s[key])
                for s in samples
                for key in (
                    "time_s",
                    "x",
                    "y",
                    "heading",
                    "speed_mps",
                    "energy_wh",
                    "soc_percent",
                    "battery_gain_wh",
                )
            ),
            "All observed physical quantities finite",
        )

        check(
            all(
                0 <= s["soc_percent"] <= 100
                for s in samples
            ),
            "Battery SOC remains within physical bounds",
        )

        check(
            all(
                s["energy_wh"] >= 0
                for s in samples
            ),
            "Battery energy remains nonnegative",
        )

        energy_change = (
            latest["energy_wh"]
            - initial["energy_wh"]
        )

        check(
            any(
                abs(
                    s["energy_wh"]
                    - initial["energy_wh"]
                ) > 1e-9
                for s in samples[1:]
            ),
            "Numerical battery energy evolves",
        )

        print(
            "SIMULATION TIME ADVANCED S:",
            latest["time_s"] - initial["time_s"],
        )

        print("DISPLACEMENT M:", displacement)
        print("BATTERY ENERGY CHANGE WH:", energy_change)
        print("OBSERVED SAMPLES:", len(samples))

        group("F: Communication during numerical execution")

        for index in range(10):

            started = time.monotonic()

            # An unauthorized foreign START provides
            # a genuine UDP request-response probe.
            # It must not alter numerical execution.

            r.send(START, foreign=True)

            r.ack(
                START,
                DENIED,
                foreign=True,
            )

            latency = (
                time.monotonic() - started
            )

            probe_latencies.append(latency)

            check(
                r.coordinator.status == "RUNNING",
                f"Execution preserved during probe {index + 1}",
            )

            time.sleep(.02)

        check(
            len(probe_latencies) == 10,
            "All ten UDP probes acknowledged",
        )

        check(
            r.handler.manager.submitted == submitted + 1,
            "Foreign probes submit no backend commands",
        )

        print(
            "UDP PROBE MEAN MS:",
            mean(probe_latencies) * 1000,
        )

        print(
            "UDP PROBE MAX MS:",
            max(probe_latencies) * 1000,
        )

        group("G: START retransmission")

        before = physical(
            r.coordinator.get_state()
        )

        submitted_before = (
            r.handler.manager.submitted
        )

        hits_before = (
            r.handler.manager.replay_hits
        )

        # The replay window is ten seconds.
        # This experiment deliberately occurs
        # shortly after the original START.

        r.send(START, confirmation=1)
        r.ack(START, ACCEPTED)

        check(
            r.handler.manager.replay_hits
            == hits_before + 1,
            "Completed START replay recognized",
        )

        check(
            r.handler.manager.submitted
            == submitted_before,
            "Retransmission does not submit another START",
        )

        r.wait(
            lambda: (
                r.coordinator.get_state()["time_s"]
                > before["time_s"]
            ),
            "Numerical execution continues after replay",
        )

        final_state = r.coordinator.get_state()

        after = physical(final_state)

        samples.append(after)

        check(
            after["time_s"] > before["time_s"],
            "Simulation clock does not reset",
        )

        check(
            r.coordinator.generation == 1,
            "Mission generation unchanged",
        )

        check(
            r.handler.armed,
            "Authorization preserved",
        )

        check(
            r.handler.pending_count == 0,
            "No unresolved command",
        )

        check(
            r.service.lifecycle_shutdowns == 0,
            "No unexpected lifecycle shutdown",
        )

        check(
            r.service.command_fault is None,
            "No command fault",
        )

        check(
            r.handler.ack_errors == 0,
            "No reported ACK transmission exception",
        )

        check(
            r.handler.acks_sent
            == len(r.received_acks),
            "All emitted command ACKs observed at recipients",
        )

        check(
            len(r.execution_children) >= 1,
            "Actual execution child process observed",
        )

        metrics = {
            "upload_to_ready_seconds": preparation_seconds,
            "start_interim_ack_seconds": interim_seconds,
            "start_final_ack_seconds": final_seconds,
            "preparation_children": sorted(
                r.preparation_children
            ),
            "execution_children": sorted(
                r.execution_children
            ),
            "simulation_time_advanced_s": (
                after["time_s"] - initial["time_s"]
            ),
            "displacement_m": math.hypot(
                after["x"] - initial["x"],
                after["y"] - initial["y"],
            ),
            "battery_energy_change_wh": (
                after["energy_wh"]
                - initial["energy_wh"]
            ),
            "udp_probe_latencies_ms": [
                x * 1000 for x in probe_latencies
            ],
            "udp_probe_mean_ms": (
                mean(probe_latencies) * 1000
            ),
            "udp_probe_max_ms": (
                max(probe_latencies) * 1000
            ),
            "communication_step_count": len(
                r.step_times
            ),
            "communication_step_max_ms": (
                max(r.step_times) * 1000
            ),
            "communication_step_mean_ms": (
                mean(r.step_times) * 1000
            ),
            "observed_samples": len(samples),
        }

        save("metrics.json", metrics)

        save(
            "numerical_samples.json",
            samples,
        )

        save(
            "final_running_state.json",
            final_state,
        )

        save(
            "running_diagnostics.json",
            r.service.get_diagnostics(),
        )

        print(
            "NUMERICAL METRICS:",
            json.dumps(metrics, indent=2),
        )

        print(
            "NAVIGATION METRICS:",
            final_state.get(
                "navigation_metrics"
            ),
        )

        group("H: Controlled shutdown and resource cleanup")

        # Context-manager exit requests shutdown
        # while the numerical mission is active.

    deadline = time.monotonic() + 10.0

    current = base.resources()

    while time.monotonic() < deadline:

        current = base.resources()

        if current == baseline:

            break

        time.sleep(.05)

    check(
        current["sockets"] == baseline["sockets"],
        "No additional process-owned network sockets",
    )

    check(
        current["threads"] == baseline["threads"],
        "No additional Python threads",
    )

    check(
        current["children"] == baseline["children"],
        "No additional multiprocessing children",
    )

    check(
        base.groups == 8,
        "All eight experiment groups executed",
    )

    print("\n========== VALIDATION SUMMARY ==========")
    print(f"EXPERIMENT GROUPS: {base.groups} / 8")
    print(f"PASSED: {base.checks} / {base.checks}")


if __name__ == "__main__":

    mp.freeze_support()

    main()
