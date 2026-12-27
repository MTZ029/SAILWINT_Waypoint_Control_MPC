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

    def experiment(operation, outcome="normal"):
        print(f"\nEXPERIMENT: {operation} / {outcome}")

        entered = Event()
        release = Event()
        armed = Event()
        history = []

        class Adapter:
            def __init__(self):
                self.status = "IDLE"

            def gate(self, name):
                if name == operation and armed.is_set():
                    history.append(name)
                    entered.set()

                    if not release.wait(10):
                        raise TimeoutError(name)

                    if outcome == "exception":
                        raise RuntimeError("Injected operation failure")

                    if outcome == "success":
                        self.status = "SUCCESS"

            def prepare(self, config):
                self.status = "READY"

            def start(self):
                self.status = "RUNNING"
                return future(self.get_state())

            def pause(self):
                self.gate("pause")
                self.status = "PAUSED"
                return future(True)

            def resume(self):
                self.gate("resume")
                self.status = "RUNNING"
                return future(True)

            def poll(self):
                self.gate("poll")
                return self.get_state()

            def abort(self):
                history.append("abort")

                if self.status not in (
                    "READY", "RUNNING", "PAUSED", "PREPARING"
                ):
                    return future(False)

                self.status = "ABORTED"
                return future(True)

            def retire(self):
                self.status = "IDLE"
                return True

            def close(self):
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

        def command(name):
            getattr(c, name)()
            items = []

            def collect():
                r = c.collect_command_result()
                if r is not None:
                    items.append(r)
                return bool(items)

            wait(collect)
            assert items[0]["accepted"], items

        def drain():
            items = []

            while True:
                r = c.collect_command_result()

                if r is None:
                    return items

                items.append(r)
                print("ACK:", r)

        try:
            c.replace(upload)
            wait(lambda: c.ready)

            g = c.generation

            command("start")

            if operation == "resume":
                command("pause")

            check(
                c.get_state()["status"] ==
                ("PAUSED" if operation == "resume"
                 else "RUNNING"),
                "Initial execution state"
            )

            armed.set()

            if operation != "poll":
                getattr(c, operation)()

            wait(entered.is_set)

            check(d.pending_operation == operation,
                  "Expected operation outstanding")

            check(c.abort() is True,
                  "Priority ABORT latched")

            check(rejected(c.abort),
                  "Duplicate ABORT rejected")

            check(rejected(c.clear),
                  "Clear blocked")

            check(rejected(lambda: c.replace(upload)),
                  "Replacement blocked")

            check(c.collect_command_result() is None,
                  "No premature acknowledgement")

            for _ in range(25):
                c.tick()
                sleep(.002)

            check(history == [operation],
                  "No concurrent ABORT execution")

            check(c.generation == g,
                  "Generation preserved")

            release.set()

            expected = {
                "normal": "ABORTED",
                "success": "SUCCESS",
                "exception": "ERROR"
            }[outcome]

            wait(
                lambda: c.status == expected
                and not d.busy
            )

            r = drain()

            names = (
                ["abort"] if operation == "poll"
                else [operation, "abort"]
            )

            check([x["command"] for x in r] == names,
                  "Acknowledgement FIFO order")

            check(all(x["generation"] == g for x in r),
                  "Acknowledgement generation correct")

            check(
                r[-1]["accepted"] ==
                (outcome == "normal"),
                "ABORT acknowledgement correct"
            )

            if outcome == "normal":
                check(history == [operation, "abort"],
                      "ABORT executed exactly once")
            else:
                check("abort" not in history,
                      "No inappropriate backend ABORT")

            check(c.status == expected,
                  "Expected final coordinator state")

            check(c.collect_command_result() is None,
                  "Acknowledgements consumed once")

        finally:
            release.set()
            c.close()
            wait(lambda: c.status == "CLOSED")

            check(c.get_state()["status"] == "CLOSED",
                  "Coordinator closed")

            check(not d.busy,
                  "No outstanding operation")

    experiment("pause")
    experiment("resume")
    experiment("poll")
    experiment("poll", "success")
    experiment("pause", "exception")

    assert count == 85, count

    print(f"\nEDGE CASE CHECKS PASSED: {count}/85")


if __name__ == "__main__":
    main()
