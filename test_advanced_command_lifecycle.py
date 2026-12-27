'''Targeted simulation-only command lifecycle validation.'''

import json

from test_advanced_command_integration import (
    M,
    fixture,
    send,
    arm,
    start,
    command,
)

from advanced_qgc_communication import (
    AdvancedCommunication,
)


checks = 0
groups = 0


def check(condition, description):

    global checks

    if not condition:
        raise AssertionError(description)

    checks += 1

    print("PASS:", description)


def group(description):

    global groups

    groups += 1

    print("\n" + "=" * 70)
    print(description)
    print("=" * 70)


def pause(confirmation=0, system=255, component=190):

    return command(
        M.MAV_CMD_DO_PAUSE_CONTINUE,
        p1=0,
        confirmation=confirmation,
        system=system,
        component=component,
    )


def resume(confirmation=0):

    return command(
        M.MAV_CMD_DO_PAUSE_CONTINUE,
        p1=1,
        confirmation=confirmation,
    )


def abort(confirmation=0):

    return command(
        M.MAV_CMD_DO_FLIGHTTERMINATION,
        p1=1,
        confirmation=confirmation,
    )


def latest_ack(c, expected):

    check(bool(c.acks), "ACK available")

    check(
        c.acks[-1][1] == expected,
        f"Expected ACK result {expected}",
    )


def successful(c, backend, service, message):

    before = len(backend.calls)

    send(c, service, message)

    check(
        len(backend.calls) == before + 1,
        "Exactly one backend submission",
    )

    check(
        backend.pending is not None,
        "Backend command pending",
    )

    latest_ack(c, M.MAV_RESULT_IN_PROGRESS)

    backend.complete(accepted=True)

    service.step()

    latest_ack(c, M.MAV_RESULT_ACCEPTED)

    check(
        not service.closing,
        "Healthy execution does not trigger shutdown",
    )


def failed(c, backend, service, message):

    before = len(backend.calls)

    send(c, service, message)

    check(
        len(backend.calls) == before + 1,
        "Exactly one failed command submission",
    )

    check(
        backend.pending is not None,
        "Command pending before injected failure",
    )

    latest_ack(c, M.MAV_RESULT_IN_PROGRESS)

    backend.complete(accepted=False)

    service.step()

    latest_ack(c, M.MAV_RESULT_FAILED)


def setup(state="READY"):

    c, r, backend, handler, service = fixture()

    send(c, service, arm())

    latest_ack(c, M.MAV_RESULT_ACCEPTED)

    check(handler.armed, "Authorization established")

    if state in ("RUNNING", "PAUSED"):

        successful(
            c, backend, service, start()
        )

    if state == "PAUSED":

        successful(
            c, backend, service, pause()
        )

    check(
        backend.status == state,
        f"Initial backend state: {state}",
    )

    check(
        not service.closing,
        "Service initially healthy",
    )

    return c, r, backend, handler, service


def cleanup(c, backend, handler, service):

    backend.close_allowed = True
    backend.close_failure = False

    check(
        service.shutdown(timeout=2.0),
        "Controlled cleanup completed",
    )

    check(service.closed, "Service closed")

    check(c.closed, "Connection closed")

    check(
        backend.status == "CLOSED",
        "Backend closure confirmed",
    )

    check(
        handler.pending_count == 0,
        "No unresolved commands",
    )

    check(
        not handler.armed,
        "Authorization revoked after cleanup",
    )


def verify_lifecycle_shutdown(
    c, backend, handler, service
):

    check(
        not handler.armed,
        "Failed execution revokes authorization",
    )

    check(
        service.closing or service.closed,
        "Automatic controlled shutdown initiated",
    )

    check(
        backend.close_calls >= 1,
        "Coordinator closure requested",
    )

    diagnostics = service.get_diagnostics()

    check(
        diagnostics["lifecycle_shutdowns"] == 1,
        "Exactly one lifecycle shutdown recorded",
    )

    check(
        diagnostics["lifecycle_fault"] is not None,
        "Lifecycle fault latched",
    )

    check(
        "Active mission without command authorization"
        in diagnostics["lifecycle_fault"],
        "Correct lifecycle fault reason",
    )

    check(
        diagnostics["command_fault"]
        == diagnostics["lifecycle_fault"],
        "Lifecycle fault propagated to command diagnostics",
    )

    check(
        handler.pending_count == 0,
        "Failed command completion resolved",
    )

    check(
        not handler.manager.abort_pending,
        "No unresolved priority ABORT",
    )

    print(
        "LIFECYCLE DIAGNOSTICS:",
        json.dumps(diagnostics, default=str),
    )


def active_failure(title, state, message):

    group(title)

    c, r, backend, handler, service = setup(state)

    try:

        failed(c, backend, service, message)

        verify_lifecycle_shutdown(
            c, backend, handler, service
        )

    finally:

        cleanup(c, backend, handler, service)


def main():

    group("A: START failure from READY")

    c, r, backend, handler, service = setup()

    try:

        failed(c, backend, service, start())

        check(
            backend.status == "READY",
            "Failed START leaves backend READY",
        )

        check(
            not handler.armed,
            "Failed START revokes authorization",
        )

        check(
            not service.closing,
            "Inactive backend remains recoverable",
        )

        check(
            backend.close_calls == 0,
            "No unnecessary shutdown",
        )

        check(
            service.lifecycle_shutdowns == 0,
            "No lifecycle fault recorded",
        )

        send(c, service, arm())

        latest_ack(c, M.MAV_RESULT_ACCEPTED)

        check(
            handler.armed,
            "Fresh authorization permitted",
        )

        successful(
            c, backend, service, start()
        )

        check(
            backend.status == "RUNNING",
            "Fresh START succeeds after recovery",
        )

    finally:

        cleanup(c, backend, handler, service)


    active_failure(
        "B: PAUSE failure from RUNNING",
        "RUNNING",
        pause(),
    )


    active_failure(
        "C: RESUME failure from PAUSED",
        "PAUSED",
        resume(),
    )


    active_failure(
        "D: ABORT failure from RUNNING",
        "RUNNING",
        abort(),
    )


    active_failure(
        "E: ABORT failure from PAUSED",
        "PAUSED",
        abort(),
    )


    group("F: ABORT failure from READY")

    c, r, backend, handler, service = setup()

    try:

        failed(c, backend, service, abort())

        check(
            backend.status == "READY",
            "Inactive backend remains READY",
        )

        check(
            not handler.armed,
            "Authorization revoked",
        )

        check(
            not service.closing,
            "No unnecessary lifecycle shutdown",
        )

        check(
            service.lifecycle_shutdowns == 0,
            "Lifecycle shutdown counter unchanged",
        )

        send(c, service, arm())

        latest_ack(c, M.MAV_RESULT_ACCEPTED)

        check(
            handler.armed,
            "Inactive mission can be reauthorized",
        )

    finally:

        cleanup(c, backend, handler, service)


    group("G: Failed START followed by recovery ABORT")

    c, r, backend, handler, service = setup()

    try:

        failed(c, backend, service, start())

        check(
            not service.closing,
            "Failed inactive START remains recoverable",
        )

        send(c, service, abort())

        latest_ack(c, M.MAV_RESULT_IN_PROGRESS)

        check(
            handler.manager.abort_pending,
            "Pending ABORT exposed by public property",
        )

        backend.complete(accepted=True)

        service.step()

        latest_ack(c, M.MAV_RESULT_ACCEPTED)

        check(
            backend.status == "ABORTED",
            "Recovery ABORT completed",
        )

        check(
            not handler.manager.abort_pending,
            "ABORT pending property cleared",
        )

        check(
            not service.closing,
            "Successful recovery avoids unnecessary closure",
        )

        check(
            service.lifecycle_shutdowns == 0,
            "No lifecycle shutdown during successful recovery",
        )

    finally:

        cleanup(c, backend, handler, service)


    group("H: Retransmissions during lifecycle shutdown")

    c, r, backend, handler, service = setup("RUNNING")

    try:

        backend.close_allowed = False

        failed(c, backend, service, pause())

        verify_lifecycle_shutdown(
            c, backend, handler, service
        )

        before_calls = list(backend.calls)
        before_acks = len(c.acks)

        send(
            c,
            service,
            pause(confirmation=1),
            resume(),
            arm(),
            start(),
        )

        check(
            backend.calls == before_calls,
            "No new execution during shutdown",
        )

        check(
            len(c.acks) == before_acks,
            "No incoming command processing during shutdown",
        )

        check(
            not handler.armed,
            "Retransmissions cannot reauthorize mission",
        )

        check(
            service.lifecycle_shutdowns == 1,
            "Repeated iterations do not duplicate shutdown",
        )

        check(
            not c.closed,
            "Connection retained until backend closure",
        )

    finally:

        cleanup(c, backend, handler, service)


    group("I: Delayed backend closure and ACK ordering")

    c, r, backend, handler, service = setup("PAUSED")

    try:

        backend.close_allowed = False

        failed(c, backend, service, resume())

        verify_lifecycle_shutdown(
            c, backend, handler, service
        )

        for _ in range(5):

            service.step()

            check(
                not service.closed,
                "Service waits for backend closure",
            )

            check(
                not c.closed,
                "Communication resources retained",
            )

            check(
                service.lifecycle_shutdowns == 1,
                "Lifecycle fault recorded only once",
            )

        failure_event = (
            "ACK",
            M.MAV_CMD_DO_PAUSE_CONTINUE,
            M.MAV_RESULT_FAILED,
        )

        check(
            failure_event in c.events,
            "Final FAILED ACK recorded before closure",
        )

        check(
            not c.closed,
            "FAILED ACK emitted while connection open",
        )

        backend.close_allowed = True

        check(
            service.shutdown(timeout=2.0),
            "Delayed backend closure succeeds",
        )

        check(c.closed, "Connection eventually closed")

        check(
            backend.status == "CLOSED",
            "Backend closure confirmed",
        )

        print("EVENT ORDER:", c.events)

    finally:

        cleanup(c, backend, handler, service)


    group("J: Foreign sender cannot trigger shutdown")

    c, r, backend, handler, service = setup("RUNNING")

    try:

        before = list(backend.calls)

        send(
            c,
            service,
            pause(system=254, component=191),
        )

        latest_ack(c, M.MAV_RESULT_DENIED)

        check(
            backend.calls == before,
            "Foreign command not dispatched",
        )

        check(
            handler.armed,
            "Original authorization preserved",
        )

        check(
            backend.status == "RUNNING",
            "Healthy simulation remains RUNNING",
        )

        check(
            not service.closing,
            "Foreign command does not trigger shutdown",
        )

        check(
            service.lifecycle_shutdowns == 0,
            "No lifecycle fault",
        )

    finally:

        cleanup(c, backend, handler, service)


    group("K: Unknown retransmission is harmless")

    c, r, backend, handler, service = setup("RUNNING")

    try:

        before = list(backend.calls)

        send(
            c,
            service,
            pause(confirmation=1),
        )

        latest_ack(c, M.MAV_RESULT_DENIED)

        check(
            backend.calls == before,
            "Unknown retransmission not dispatched",
        )

        check(
            handler.armed,
            "Authorization retained",
        )

        check(
            backend.status == "RUNNING",
            "Mission continues normally",
        )

        check(
            not service.closing,
            "Unknown retry does not trigger shutdown",
        )

        check(
            service.lifecycle_shutdowns == 0,
            "No lifecycle fault recorded",
        )

    finally:

        cleanup(c, backend, handler, service)


    group("L: Pre-existing unauthorized active mission")

    c, r, backend, handler, service = fixture()

    try:

        backend.status = "RUNNING"

        check(
            not handler.armed,
            "Injected active state has no authorization",
        )

        before = len(c.acks)

        c.incoming.append(arm())

        service.step()

        verify_lifecycle_shutdown(
            c, backend, handler, service
        )

        check(
            len(c.acks) == before,
            "Unauthorized active state detected before receive",
        )

        check(
            len(c.incoming) == 1,
            "Incoming message not processed",
        )

    finally:

        cleanup(c, backend, handler, service)


    group("M: Healthy repeated PAUSE and RESUME")

    c, r, backend, handler, service = setup("RUNNING")

    try:

        for index in range(3):

            successful(
                c, backend, service, pause()
            )

            check(
                backend.status == "PAUSED",
                "Healthy PAUSE completed",
            )

            check(
                handler.armed,
                "Authorization preserved while paused",
            )

            successful(
                c, backend, service, resume()
            )

            check(
                backend.status == "RUNNING",
                "Healthy RESUME completed",
            )

            check(
                handler.armed,
                "Authorization preserved after resume",
            )

            check(
                service.lifecycle_shutdowns == 0,
                "No false lifecycle shutdown",
            )

            print("Healthy cycle:", index + 1)

        successful(
            c, backend, service, abort()
        )

        check(
            backend.status == "ABORTED",
            "Normal ABORT succeeds",
        )

        check(
            not handler.armed,
            "Normal ABORT revokes authorization",
        )

        check(
            service.lifecycle_shutdowns == 0,
            "Normal ABORT is not a lifecycle fault",
        )

    finally:

        cleanup(c, backend, handler, service)


    group("N: Legacy service without command handler")

    c, r, backend, handler, unused_service = fixture()

    service = AdvancedCommunication(
        c,
        r,
        backend,
    )

    try:

        backend.status = "RUNNING"

        service.step()

        check(
            not service.closing,
            "Legacy service unaffected by authorization guard",
        )

        check(
            backend.status == "RUNNING",
            "Legacy backend remains RUNNING",
        )

        check(
            service.lifecycle_shutdowns == 0,
            "Legacy service records no lifecycle fault",
        )

        check(
            service.lifecycle_fault is None,
            "Legacy lifecycle fault remains empty",
        )

        check(
            not service.get_diagnostics()[
                "command_handler_enabled"
            ],
            "Legacy command handler remains disabled",
        )

    finally:

        check(
            service.shutdown(timeout=2.0),
            "Legacy service cleanup completed",
        )

        check(c.closed, "Legacy connection closed")

        check(
            backend.status == "CLOSED",
            "Legacy backend closed",
        )


    check(
        groups == 14,
        "All fourteen experiment groups completed",
    )

    print("\nLIFECYCLE VALIDATION SUMMARY")
    print("Experiment groups:", groups, "/ 14")

    print(
        "COMMAND LIFECYCLE CHECKS PASSED:",
        checks,
        "/",
        checks,
    )


if __name__ == "__main__":
    main()
