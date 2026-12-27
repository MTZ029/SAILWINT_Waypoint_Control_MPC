import multiprocessing as mp
import threading
import hashlib

from pathlib import Path
from time import monotonic, sleep
from unittest.mock import patch

from advanced_qgc_adapter import AdvancedQGCAdapter
import recoverable_process_worker as worker_module


checks = []


def check(condition, description):

    if not condition:
        raise AssertionError(description)

    checks.append(description)
    print("PASS |", description)


def wait_until(predicate, timeout=10.):

    deadline = monotonic() + timeout

    while monotonic() < deadline:

        if predicate():
            return

        sleep(.01)

    raise TimeoutError("Condition not reached")


def main():

    expected = {
        "advanced_qgc_preparation_process.py":
            "72E03DE1FFF1D82BE92BA9B0B1D2E7106182D93D2B039479E2F347B028EB7697",

        "advanced_qgc_adapter.py":
            "C4372F5C366316E4F0DE0DEA58B2C1DC5905BF0D651572E3AA6526A7EB6A3A2D",

        "recoverable_process_worker.py":
            "FF6926A39EFA1DCEF43113ED0592510573A5A5F2199D40A29449E393B8087235",

        "mavlink_interface.py":
            "DAD65B6238C90206E6D776D55315BC67EEC7D997A5DE980C7516762801221F27"
    }

    def verify_sources():

        for name, reference in expected.items():

            actual = hashlib.sha256(
                Path(name).read_bytes()
            ).hexdigest().upper()

            assert actual == reference, name

    verify_sources()

    print("SOURCE BASELINE VERIFIED")

    initial_children = {
        child.pid
        for child in mp.active_children()
    }

    initial_threads = {
        thread.ident
        for thread in threading.enumerate()
    }

    for operation in ("close", "retire"):

        print(
            "\nEXPERIMENT:",
            operation.upper(),
            "DURING GENUINE POOL RECOVERY"
        )

        entered = threading.Event()
        release = threading.Event()

        original_replace = (
            worker_module.replace_process_pool
        )

        def gated_replace(*args, **kwargs):

            entered.set()

            if not release.wait(timeout=20.):
                raise TimeoutError(
                    "Test recovery gate expired"
                )

            return original_replace(
                *args, **kwargs
            )

        adapter = AdvancedQGCAdapter()

        optimizer = __import__('inspect').signature(AdvancedQGCAdapter).parameters['optimizer_factory'].default()

        # Deliberately attach the genuine optimizer
        # without running an entire vessel mission.
        adapter._optimizer = optimizer
        adapter._status = "ABORTED"

        try:

            with patch.object(
                worker_module,
                "replace_process_pool",
                side_effect=gated_replace
            ):

                optimizer._begin_recovery(request_id=1, reason='Injected adapter recovery experiment')

                check(
                    entered.wait(timeout=5.),
                    "Actual recovery manager entered"
                )

                check(
                    optimizer._recovery_pool is not None,
                    "Original pool ownership retained"
                )

                check(
                    optimizer._recovery is not None,
                    "Recovery future retained"
                )

                action = getattr(
                    adapter,
                    operation
                )

                started = monotonic()

                result = action(timeout=.25)

                elapsed = monotonic() - started

                print(
                    "FIRST ATTEMPT TIME:",
                    elapsed
                )

                check(
                    result is False,
                    "Incomplete cleanup reported"
                )

                check(
                    elapsed < 1.,
                    "Adapter returns within observation budget"
                )

                expected_status = (
                    "CLOSING"
                    if operation == "close"
                    else "RETIRING"
                )

                check(
                    adapter.get_state()["status"]
                    == expected_status,
                    "Correct incomplete lifecycle published"
                )

                check(
                    adapter._optimizer is optimizer,
                    "Genuine optimizer ownership retained"
                )

                check(
                    not adapter._closed,
                    "No premature CLOSED flag"
                )

                check(
                    optimizer._cleanup_thread is not None
                    and optimizer._cleanup_thread.is_alive(),
                    "Actual cleanup thread remains active"
                )

                check(
                    not optimizer._recovery.done(),
                    "Unfinished recovery not discarded"
                )

                cleanup_thread = (
                    optimizer._cleanup_thread
                )

                check(
                    action(timeout=.1) is False,
                    "Repeated incomplete attempt reported"
                )

                check(
                    optimizer._cleanup_thread
                    is cleanup_thread,
                    "No duplicate cleanup thread"
                )

                release.set()

                started = monotonic()

                check(
                    action(timeout=5.) is True,
                    "Cleanup succeeds after recovery release"
                )

                print(
                    "RETRY TIME:",
                    monotonic() - started
                )

                check(
                    adapter._optimizer is None,
                    "Adapter releases confirmed optimizer"
                )

                check(
                    optimizer._recovery is None,
                    "Recovery future released"
                )

                check(
                    optimizer._recovery_pool is None,
                    "Original pool released"
                )

                check(
                    optimizer._closed,
                    "Genuine optimizer confirms CLOSED"
                )

                check(
                    not cleanup_thread.is_alive(),
                    "Cleanup thread terminated"
                )

                expected_final = (
                    "CLOSED"
                    if operation == "close"
                    else "IDLE"
                )

                check(
                    adapter.get_state()["status"]
                    == expected_final,
                    "Correct final adapter lifecycle"
                )

        finally:

            release.set()

            if not adapter.close(timeout=10.):
                raise RuntimeError(
                    "Final adapter cleanup incomplete"
                )

        check(
            adapter.get_state()["status"] == "CLOSED",
            "Final adapter shutdown confirmed"
        )

    print("\nFINAL RESOURCE VERIFICATION")

    wait_until(
        lambda: not (
            {
                child.pid
                for child in mp.active_children()
            } - initial_children
        )
    )

    check(
        not (
            {
                child.pid
                for child in mp.active_children()
            } - initial_children
        ),
        "No additional multiprocessing children"
    )

    wait_until(
        lambda: not (
            {
                thread.ident
                for thread in threading.enumerate()
            } - initial_threads
        )
    )

    check(
        not (
            {
                thread.ident
                for thread in threading.enumerate()
            } - initial_threads
        ),
        "No additional threads"
    )

    verify_sources()

    check(
        True,
        "Production source integrity preserved"
    )

    print(
        "\nGENUINE ADAPTER RECOVERY CHECKS PASSED:",
        len(checks)
    )


if __name__ == "__main__":

    mp.freeze_support()

    main()
