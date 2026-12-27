from concurrent.futures import Future
from threading import Event
from time import monotonic, sleep

from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_replacement import MissionReplacementCoordinator
from advanced_qgc_mission_bridge import convert_upload


def main():
    count = 0
    entered = Event()
    release = Event()
    history = []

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

    class Adapter:
        def __init__(self):
            self.status = "IDLE"

        def prepare(self, config):
            self.status = "READY"

        def start(self):
            history.append("start")
            entered.set()

            if not release.wait(10):
                raise TimeoutError("START gate")

            self.status = "RUNNING"
            return future(self.get_state())

        def poll(self):
            return self.get_state()

        def abort(self):
            history.append("abort")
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

    d = AdvancedQGCDispatcher(factory=Adapter)
    c = MissionReplacementCoordinator(d)

    def wait(predicate, allow_error=False):
        end = monotonic() + 10

        while monotonic() < end:
            c.tick()

            if c.status == "ERROR" and not allow_error:
                raise RuntimeError(c.error)

            if predicate():
                return

            sleep(.005)

        raise TimeoutError(
            f"State={c.status}, error={c.error}"
        )

    def results():
        items = []

        while True:
            result = c.collect_command_result()

            if result is None:
                return items

            items.append(result)
            print("ACK:", result)

    try:
        # Experiment A: cancellation before START submission.

        print("\nEXPERIMENT A: Unsubmitted START")

        c.replace(upload)
        wait(lambda: c.ready)

        g = c.generation

        check(c.ready, "A mission ready")
        check(c.start() is True, "A START queued")
        check(c.abort() is True, "A ABORT accepted")
        check(rejected(c.abort), "A duplicate ABORT rejected")
        check(not c.ready, "A mission ineligible")
        check(rejected(c.clear), "A clear blocked")
        check(rejected(lambda: c.replace(upload)),
              "A replacement blocked")

        wait(lambda: c.status == "ABORTED" and not d.busy)

        r = results()

        check(len(r) == 2, "A two acknowledgements")
        check([x["command"] for x in r] == ["start", "abort"],
              "A FIFO order")
        check(r[0]["accepted"] is False,
              "A START superseded")
        check(r[1]["accepted"] is True,
              "A ABORT confirmed")
        check(all(x["generation"] == g for x in r),
              "A generation preserved")
        check(history == ["abort"],
              "A START never executed")
        check(c.collect_command_result() is None,
              "A acknowledgements consumed once")

        # Experiment B: cancellation during submitted START.

        print("\nEXPERIMENT B: Submitted START")

        history.clear()
        c.replace(upload)
        wait(lambda: c.ready)

        g = c.generation

        check(c.start() is True, "B START queued")

        c.tick()

        check(entered.wait(5), "B START entered owner")
        check(d.pending_operation == "start",
              "B START outstanding")
        check(c.abort() is True, "B ABORT latched")
        check(rejected(c.abort), "B duplicate ABORT rejected")
        check(rejected(c.clear), "B clear blocked")
        check(rejected(lambda: c.replace(upload)),
              "B replacement blocked")
        check(rejected(c.start), "B conflicting START blocked")
        check(c.collect_command_result() is None,
              "B no premature acknowledgement")

        for _ in range(50):
            c.tick()
            sleep(.002)

        check(history == ["start"],
              "B no concurrent ABORT execution")
        check(c.generation == g,
              "B generation unchanged while pending")

        release.set()

        # Deliberately do not consume START acknowledgement.

        wait(lambda: c.status == "ABORTED" and not d.busy)

        check(history == ["start", "abort"],
              "B ABORT executed without ACK consumption")

        r = results()

        check(len(r) == 2, "B two acknowledgements")
        check([x["command"] for x in r] == ["start", "abort"],
              "B FIFO order")
        check(all(x["accepted"] is True for x in r),
              "B both commands confirmed")
        check(all(x["generation"] == g for x in r),
              "B correct acknowledgement generation")
        check(c.get_state()["status"] == "ABORTED",
              "B terminal backend state")
        check(c.collect_command_result() is None,
              "B acknowledgements consumed once")

    finally:
        release.set()
        c.close()
        wait(lambda: c.status == "CLOSED", True)

        check(c.get_state()["status"] == "CLOSED",
              "Coordinator closed")
        check(not d.busy, "No outstanding operation")

    print(f"\nPRIORITY ABORT CHECKS PASSED: {count}/34")


if __name__ == "__main__":
    main()
