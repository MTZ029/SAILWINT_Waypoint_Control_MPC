from concurrent.futures import Future
from threading import Event
from time import monotonic, sleep

from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_replacement import MissionReplacementCoordinator
from advanced_qgc_mission_bridge import convert_upload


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

    def future(value):
        f = Future()
        f.set_result(value)
        return f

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

    def experiment(case):
        print(f"\nEXPERIMENT {case}")

        entered = Event()
        release = Event()
        history = []

        class Adapter:
            def __init__(self):
                self.status = "IDLE"
                self.close_attempts = 0

            def gate(self, name):
                history.append(name)

                if (
                    (case == "B" and name == "start")
                    or
                    (case == "C" and name == "abort")
                ):
                    entered.set()

                    if not release.wait(10):
                        raise TimeoutError(name)

            def prepare(self, config):
                self.status = "READY"

            def start(self):
                self.gate("start")
                self.status = "RUNNING"
                return future(self.get_state())

            def abort(self):
                self.gate("abort")
                self.status = "ABORTED"
                return future(True)

            def poll(self):
                return self.get_state()

            def retire(self):
                self.status = "IDLE"
                return True

            def close(self):
                history.append("close")
                self.close_attempts += 1

                if case == "D" and self.close_attempts == 1:
                    return False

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

        d = AdvancedQGCDispatcher(factory=Adapter)
        c = MissionReplacementCoordinator(d)

        def wait(predicate):
            end = monotonic() + 10

            while monotonic() < end:
                c.tick()

                if predicate():
                    return

                sleep(.005)

            raise TimeoutError(
                f"State={c.status}, error={c.error}"
            )

        def drain():
            items = []

            while True:
                result = c.collect_command_result()

                if result is None:
                    return items

                items.append(result)
                print("ACK:", result)

        try:
            c.replace(upload)
            wait(lambda: c.ready)

            g = c.generation

            check(c.ready, "Mission ready")

            if case in ("A", "B"):
                check(c.start() is True, "START queued")

                if case == "B":
                    c.tick()

                    check(entered.wait(5),
                          "START entered owner")

                    check(d.pending_operation == "start",
                          "START outstanding")

                check(c.abort() is True, "ABORT latched")

            elif case == "C":
                check(c.abort() is True, "ABORT queued")

                c.tick()

                check(entered.wait(5),
                      "ABORT entered owner")

                check(d.pending_operation == "abort",
                      "ABORT outstanding")

            c.close()

            check(not c.ready,
                  "Shutdown removes readiness")

            check(rejected(c.start),
                  "START blocked during shutdown")

            check(rejected(c.abort),
                  "ABORT blocked during shutdown")

            check(rejected(c.clear),
                  "Clear blocked during shutdown")

            check(rejected(lambda: c.replace(upload)),
                  "Replacement blocked during shutdown")

            if case in ("B", "C"):
                for _ in range(25):
                    c.tick()
                    sleep(.002)

                expected = (
                    ["start"] if case == "B"
                    else ["abort"]
                )

                check(history == expected,
                      "CLOSE waits for owner")

                check(c.collect_command_result() is None,
                      "No premature acknowledgement")

            release.set()

            if case == "D":
                wait(lambda: c.status == "ERROR"
                     and not d.busy)

                check(c.error == "Close incomplete",
                      "Incomplete close reported")

                check(c.get_state()["status"] != "CLOSED",
                      "No false CLOSED snapshot")

                check(history == ["close"],
                      "One failed close attempt")

                c.close()

            wait(lambda: c.status == "CLOSED")

            r = drain()

            expected_history = {
                "A": ["close"],
                "B": ["start", "close"],
                "C": ["abort", "close"],
                "D": ["close", "close"]
            }[case]

            check(history == expected_history,
                  "Backend execution order correct")

            expected_names = {
                "A": ["start", "abort"],
                "B": ["start", "abort"],
                "C": ["abort"],
                "D": []
            }[case]

            check(
                [x["command"] for x in r] == expected_names,
                "Acknowledgement FIFO order"
            )

            expected_acceptance = {
                "A": [False, False],
                "B": [True, False],
                "C": [True],
                "D": []
            }[case]

            check(
                [x["accepted"] for x in r]
                == expected_acceptance,
                "Acknowledgement outcomes correct"
            )

            if case in ("A", "B"):
                check(r[-1]["error"] == "Shutdown requested",
                      "ABORT supersession explicit")

            if case == "A":
                check(r[0]["error"] == "Superseded by ABORT",
                      "START supersession preserved")

            check(all(x["generation"] == g for x in r),
                  "Acknowledgement generations correct")

            check(c.generation == g,
                  "Mission generation preserved")

            check(c.collect_command_result() is None,
                  "Acknowledgements consumed once")

            check(c.get_state()["status"] == "CLOSED",
                  "Backend CLOSED confirmed")

            check(c.upload is None,
                  "Upload released")

            check(c.backend_generation is None,
                  "Backend identity released")

            check(not d.busy,
                  "No outstanding operation")

            check(rejected(lambda: d.submit("poll")),
                  "Closed dispatcher rejects new work")

            before = list(history)

            c.close()
            c.tick()

            check(history == before,
                  "Repeated close is idempotent")

            print("EXECUTION HISTORY:", history)

        finally:
            release.set()

            if c.status != "CLOSED":
                c.close()
                wait(lambda: c.status == "CLOSED")

    for case in ("A", "B", "C", "D"):
        experiment(case)

    print(f"\nSHUTDOWN CHECKS PASSED: {count}")


if __name__ == "__main__":
    main()
