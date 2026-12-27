from time import monotonic, sleep
from copy import deepcopy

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

    upload = convert_upload(
        [
            (54.18, 12.09),
            (54.18015, 12.09),
            (54.18055, 12.09015)
        ],
        vessel_position=(54.18, 12.09),
        initial_soc=80.,
        initial_speed_mps=1.,
        deadline_s=300.,
        wind_mode="MANUAL",
        wind_speed=7.,
        wind_direction=270.
    )

    d = AdvancedQGCDispatcher()
    c = MissionReplacementCoordinator(d)

    def wait(predicate, timeout=180, allow_error=False):
        end = monotonic() + timeout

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

    def drain():
        items = []

        while True:
            result = c.collect_command_result()

            if result is None:
                return items

            items.append(result)
            print("ACK:", result)

    try:
        print("\nMISSION A: Unsubmitted START")

        c.replace(upload)
        wait(lambda: c.ready)

        g = c.generation

        check(c.ready, "A genuine preparation ready")
        check(c.start() is True, "A START queued")
        check(c.abort() is True, "A ABORT accepted")

        wait(lambda: c.status == "ABORTED" and not d.busy)

        r = drain()

        check(len(r) == 2, "A two acknowledgements")

        check(
            [x["command"] for x in r] == ["start", "abort"],
            "A FIFO order"
        )

        check(not r[0]["accepted"], "A START superseded")
        check(r[1]["accepted"], "A ABORT confirmed")

        check(
            all(x["generation"] == g for x in r),
            "A generation preserved"
        )

        state = c.get_state()

        check("vessel" not in state,
              "A vessel execution never initialized")

        check(not state.get("preparation_pending", False),
              "A no pending preparation")

        check(c.collect_command_result() is None,
              "A acknowledgements consumed once")

        print("MISSION A STATE:", state)

        print("\nMISSION B: Submitted START")

        c.replace(upload)
        wait(lambda: c.ready)

        g2 = c.generation

        check(g2 > g, "B independent generation")
        check(c.ready, "B genuine preparation ready")
        check(c.start() is True, "B START queued")

        c.tick()

        check(d.pending_operation == "start",
              "B START submitted")

        check(c.abort() is True,
              "B priority ABORT latched")

        check(c.collect_command_result() is None,
              "B no premature acknowledgement")

        # Do not consume START acknowledgement.
        # Cancellation must proceed independently.

        wait(lambda: c.status == "ABORTED" and not d.busy)

        r = drain()

        check(len(r) == 2, "B two acknowledgements")

        check(
            [x["command"] for x in r] == ["start", "abort"],
            "B FIFO order"
        )

        check(all(x["accepted"] for x in r),
              "B both commands confirmed")

        check(
            all(x["generation"] == g2 for x in r),
            "B generation preserved"
        )

        before = deepcopy(c.get_state())

        check(before["status"] == "ABORTED",
              "B genuine terminal state")

        check("vessel" in before,
              "B genuine vessel initialized")

        # Observe the backend for one second after ABORT.
        end = monotonic() + 1.

        while monotonic() < end:
            c.tick()
            sleep(.005)

        # Refresh the terminal backend snapshot through
        # the dispatcher after coordinator activity ends.
        assert not d.busy
        d.submit("poll")

        end = monotonic() + 10.

        while d.busy and monotonic() < end:
            result = d.collect()

            if result is not None:
                assert result[2] is None, result

            sleep(.005)

        assert not d.busy

        after = d.get_state()

        check(after["status"] == "ABORTED",
              "B refreshed backend remains aborted")

        check(before["time_s"] == after["time_s"],
              "B simulation time frozen")

        check(before["vessel"] == after["vessel"],
              "B physical state frozen")

        check(before["energy_wh"] == after["energy_wh"],
              "B battery energy frozen")

        check(c.collect_command_result() is None,
              "B acknowledgements consumed once")

        print("MISSION B STATE:", after)
        print("MISSION B DIAGNOSTICS:", d.get_diagnostics())

    finally:
        c.close()

        wait(
            lambda: c.status == "CLOSED",
            allow_error=True
        )

        check(c.get_state()["status"] == "CLOSED",
              "Coordinator closed")

        check(not d.busy,
              "No outstanding dispatcher operation")

    assert count == 30, count

    print(f"\nGENUINE PRIORITY ABORT CHECKS PASSED: {count}/30")


if __name__ == "__main__":
    main()
