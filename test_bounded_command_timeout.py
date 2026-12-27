from concurrent.futures import Future
from threading import Event
from time import monotonic, sleep

from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_replacement import MissionReplacementCoordinator
from advanced_qgc_mission_bridge import convert_upload


TIMEOUT = 0.25


def main():
    count = 0

    def check(ok, label):
        nonlocal count
        assert ok, label
        count += 1
        print("PASS |", label)

    def rejected(fn):
        try:
            fn()
        except RuntimeError:
            return True
        return False

    def collect(d, timeout=5.0):
        end = monotonic() + timeout

        while monotonic() < end:
            result = d.collect()

            if result is not None:
                return result

            sleep(.005)

        raise TimeoutError("Collection deadline exceeded")

    def experiment(command):
        print(f"\nCOMMAND TIMEOUT: {command.upper()}")

        entered = Event()
        pending = Future()
        history = []

        class Adapter:
            def __init__(self):
                self.status = {
                    "start": "READY",
                    "pause": "RUNNING",
                    "resume": "PAUSED",
                    "abort": "RUNNING"
                }[command]

            def stall(self, name):
                history.append(name)
                entered.set()
                return pending

            def start(self):
                return self.stall("start")

            def pause(self):
                return self.stall("pause")

            def resume(self):
                return self.stall("resume")

            def abort(self):
                return self.stall("abort")

            def close(self):
                history.append("close")
                self.status = "CLOSED"
                return True

            def get_state(self):
                return dict(
                    status=self.status,
                    simulation_only=True,
                    preparation_pending=False
                )

            def get_diagnostics(self):
                return {}

        d = AdvancedQGCDispatcher(
            factory=Adapter,
            command_timeout=TIMEOUT
        )

        try:
            start = monotonic()

            d.submit(command)

            check(entered.wait(2),
                  "Command entered owner")

            check(d.pending_operation == command,
                  "Pending operation correct")

            check(d.collect() is None,
                  "No premature result")

            result = collect(d)

            elapsed = monotonic() - start

            print("TIMEOUT RESULT:", result)
            print("ELAPSED SECONDS:", elapsed)

            check(result[0] == command,
                  "Command identity preserved")

            check(result[1] is None,
                  "No false successful result")

            check("execution unconfirmed" in str(result[2]),
                  "Execution uncertainty explicit")

            check(TIMEOUT <= elapsed < 2.0,
                  "Observed timeout within diagnostic budget")

            check(not d.busy,
                  "Owner available after timeout")

            check(not pending.done(),
                  "Underlying future still unresolved")

            blocked = (
                "prepare", "poll", "start",
                "pause", "resume", "abort", "retire"
            )

            for operation in blocked:
                check(
                    rejected(
                        lambda op=operation: d.submit(op)
                    ),
                    f"{operation.upper()} blocked after timeout"
                )

            # Simulate an acknowledgement arriving late.
            pending.set_result(
                {"status": "RUNNING"}
                if command == "start"
                else True
            )

            check(d.collect() is None,
                  "Late acknowledgement not republished")

            check(rejected(lambda: d.submit("poll")),
                  "Late acknowledgement cannot unlock dispatcher")

            check(history == [command],
                  "No automatic command retry")

            d.submit("close")

            result = collect(d)

            check(result == ("close", True, None),
                  "Shutdown confirmed")

            check(d.get_state()["status"] == "CLOSED",
                  "Closed snapshot published")

            check(not d.busy,
                  "No outstanding operation")

            check(history == [command, "close"],
                  "Backend execution order correct")

            check(rejected(lambda: d.submit("start")),
                  "Closed dispatcher rejects START")

            print("EXECUTION HISTORY:", history)

        finally:
            if not pending.done():
                pending.set_result(False)

            if d.busy:
                collect(d)

            if d.get_state()["status"] != "CLOSED":
                d.submit("close")
                collect(d)

    for command in ("start", "pause", "resume", "abort"):
        experiment(command)

    print("\nCOORDINATOR TIMEOUT WITH PRIORITY ABORT")

    entered = Event()
    pending = Future()
    history = []

    class CoordinatorAdapter:
        def __init__(self):
            self.status = "IDLE"

        def prepare(self, config):
            self.status = "READY"

        def poll(self):
            return self.get_state()

        def start(self):
            history.append("start")
            entered.set()
            return pending

        def abort(self):
            history.append("abort")
            self.status = "ABORTED"
            return True

        def retire(self):
            self.status = "IDLE"
            return True

        def close(self):
            history.append("close")
            self.status = "CLOSED"
            return True

        def get_state(self):
            return dict(
                status=self.status,
                simulation_only=True,
                preparation_pending=False
            )

        def get_diagnostics(self):
            return {}

    upload = convert_upload(
        [(54.18, 12.09), (54.18015, 12.09)],
        vessel_position=(54.18, 12.09),
        initial_soc=80.,
        initial_speed_mps=1.,
        deadline_s=300.,
        wind_mode="MANUAL",
        wind_speed=7.,
        wind_direction=270.
    )

    d = AdvancedQGCDispatcher(
        factory=CoordinatorAdapter,
        command_timeout=TIMEOUT
    )

    c = MissionReplacementCoordinator(d)

    def wait(predicate, timeout=5.0):
        end = monotonic() + timeout

        while monotonic() < end:
            c.tick()

            if predicate():
                return

            sleep(.005)

        raise TimeoutError(
            f"State={c.status}, error={c.error}"
        )

    try:
        c.replace(upload)
        wait(lambda: c.ready)

        g = c.generation

        check(c.ready, "Mission ready")

        check(c.start() is True,
              "START queued")

        c.tick()

        check(entered.wait(2),
              "START entered owner")

        check(c.abort() is True,
              "Priority ABORT latched")

        check(c.collect_command_result() is None,
              "No premature acknowledgement")

        wait(lambda: c.status == "ERROR" and not d.busy)

        check(c.status == "ERROR",
              "Coordinator enters ERROR")

        check("execution unconfirmed" in str(c.error),
              "Timeout reason preserved")

        r1 = c.collect_command_result()
        r2 = c.collect_command_result()

        print("START ACK:", r1)
        print("ABORT ACK:", r2)

        check(r1 is not None and r2 is not None,
              "Both acknowledgements delivered")

        check(
            [r1["command"], r2["command"]]
            == ["start", "abort"],
            "Acknowledgement FIFO preserved"
        )

        check(
            not r1["accepted"] and not r2["accepted"],
            "Neither command falsely confirmed"
        )

        check(
            r1["generation"] == g
            and r2["generation"] == g,
            "Acknowledgement generations preserved"
        )

        check(c.collect_command_result() is None,
              "Acknowledgements consumed once")

        check(history == ["start"],
              "No unconfirmed ABORT execution")

        check(not c.ready,
              "Mission no longer eligible")

        check(rejected(c.start),
              "START rejected in ERROR")

        check(rejected(c.abort),
              "ABORT rejected in ERROR")

        check(rejected(c.clear),
              "Clear rejected in ERROR")

        check(rejected(lambda: c.replace(upload)),
              "Replacement rejected in ERROR")

        pending.set_result({
            "status": "RUNNING",
            "simulation_only": True
        })

        for _ in range(25):
            c.tick()
            sleep(.005)

        check(c.status == "ERROR",
              "Late START cannot restore RUNNING")

        check(c.collect_command_result() is None,
              "No duplicate late acknowledgement")

        check(c.generation == g,
              "Mission generation unchanged")

        c.close()

        wait(lambda: c.status == "CLOSED")

        check(c.get_state()["status"] == "CLOSED",
              "Coordinator shutdown confirmed")

        check(history == ["start", "close"],
              "Shutdown-only recovery confirmed")

        check(not d.busy,
              "No outstanding dispatcher operation")

        check(c.upload is None,
              "Upload released")

        check(c.backend_generation is None,
              "Backend identity released")

    finally:
        if not pending.done():
            pending.set_result(False)

        if c.status != "CLOSED":
            c.close()
            wait(lambda: c.status == "CLOSED")

    print("\nINVALID TIMEOUT CONFIGURATIONS")

    for value in (0, -1, float("nan"), float("inf")):
        invalid = False

        try:
            AdvancedQGCDispatcher(
                command_timeout=value
            )
        except ValueError:
            invalid = True

        check(invalid,
              f"Invalid timeout rejected: {value}")

    assert count == 126, count

    print(f"\nCOMMAND TIMEOUT CHECKS PASSED: {count}/126")


if __name__ == "__main__":
    main()
