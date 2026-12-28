import json
import os

from copy import deepcopy
from dataclasses import FrozenInstanceError
from pathlib import Path

from advanced_route_identity import (
    extract_route_identity,
    INACTIVE_STATES,
)


passed = 0
groups = 0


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


def rejected(snapshot, generation, label):

    try:
        extract_route_identity(snapshot, generation)
    except ValueError:
        check(True, label)
    else:
        raise AssertionError(
            f"Invalid input accepted: {label}"
        )


state = {
    "simulation_only": True,
    "status": "RUNNING",
    "mission_version": 1,
    "route_activations": 0,
    "waypoint_index": 0,
    "waypoint_count": 2,
    "time_s": 0.0,
    "vessel": {
        "x": 0.0,
        "y": 0.0,
    },
    "remaining_route": [
        [0.0, 16.67923899614521],
        [9.761370407503621, 61.15720965441862],
    ],
}

generation = 7


group("Initial route identity")

before = deepcopy(state)

first = extract_route_identity(
    state,
    generation,
)

check(first.visible, "Initial route visible")

check(first.generation == 7, "Generation retained")

check(
    first.mission_version == 1,
    "Mission version retained",
)

check(
    first.route_activations == 0,
    "Activation count retained",
)

check(
    first.waypoint_index == 0,
    "Waypoint index retained",
)

check(
    first.time_s == 0.0,
    "Simulation time retained",
)

check(
    first.position == (0.0, 0.0),
    "Position retained",
)

check(
    len(first.targets) == 2,
    "Both route targets retained",
)

check(
    first.optimization_identity == (7, 0),
    "Optimization identity correct",
)

check(
    first.revision_identity == (7, 1),
    "Revision identity correct",
)

check(
    len(first.geometry_identity) == 3,
    "Geometry contains vessel and targets",
)

check(
    state == before,
    "Original snapshot unchanged",
)


group("Normal vessel movement")

moving = deepcopy(state)

moving["vessel"]["y"] = 5.0
moving["time_s"] = 5.0

second = extract_route_identity(
    moving,
    generation,
)

check(
    second.geometry_identity != first.geometry_identity,
    "Movement changes displayed geometry",
)

check(
    second.optimization_identity == first.optimization_identity,
    "Movement is not route activation",
)

check(
    second.revision_identity == first.revision_identity,
    "Movement preserves revision",
)

check(
    second.targets == first.targets,
    "Movement preserves targets",
)

check(
    second.time_s > first.time_s,
    "Navigation time advances",
)


group("Waypoint progress")

progress = deepcopy(moving)

progress["waypoint_index"] = 1

progress["remaining_route"].pop(0)

progress["vessel"]["y"] = 17.0

progress["time_s"] = 25.0

third = extract_route_identity(
    progress,
    generation,
)

check(
    third.waypoint_index == 1,
    "Waypoint progress retained",
)

check(
    len(third.targets) == 1,
    "Reached waypoint removed",
)

check(
    third.optimization_identity == second.optimization_identity,
    "Waypoint progress is not activation",
)

check(
    third.geometry_identity != second.geometry_identity,
    "Waypoint progress changes geometry",
)

check(
    third.targets[-1] == first.targets[-1],
    "Final destination preserved",
)


group("Mission revision without activation")

revised = deepcopy(progress)

revised["mission_version"] = 2

revision = extract_route_identity(
    revised,
    generation,
)

check(
    revision.revision_identity != third.revision_identity,
    "Mission revision changes revision identity",
)

check(
    revision.optimization_identity == third.optimization_identity,
    "Revision alone is not activation",
)

check(
    revision.geometry_identity == third.geometry_identity,
    "Revision alone need not change geometry",
)


group("Synthetic accepted optimization")

activated = deepcopy(revised)

activated["mission_version"] = 3

activated["route_activations"] = 1

activated["remaining_route"].insert(
    0,
    [4.0, 30.0],
)

fourth = extract_route_identity(
    activated,
    generation,
)

check(
    fourth.optimization_identity != revision.optimization_identity,
    "Activation changes optimization identity",
)

check(
    fourth.route_activations == 1,
    "Explicit activation count retained",
)

check(
    fourth.revision_identity != revision.revision_identity,
    "Updated mission revision retained",
)

check(
    fourth.geometry_identity != revision.geometry_identity,
    "Updated route geometry retained",
)

check(
    fourth.targets[-1] == first.targets[-1],
    "Final mandatory destination preserved",
)


group("Pending and rejected candidate")

for pending in (True, False):

    candidate = deepcopy(activated)

    candidate["optimization_pending"] = pending

    candidate["candidate_pending"] = pending

    candidate["candidate_route"] = [
        [999.0, 999.0],
    ]

    identity = extract_route_identity(
        candidate,
        generation,
    )

    check(
        identity.geometry_identity == fourth.geometry_identity,
        f"Candidate pending={pending}: active geometry retained",
    )

    check(
        identity.optimization_identity == fourth.optimization_identity,
        f"Candidate pending={pending}: activation identity retained",
    )

    check(
        (999.0, 999.0) not in identity.targets,
        f"Candidate pending={pending}: candidate excluded",
    )


group("PAUSE and RESUME")

paused = deepcopy(activated)

paused["status"] = "PAUSED"

pause_identity = extract_route_identity(
    paused,
    generation,
)

check(
    pause_identity.visible,
    "Paused route remains visible",
)

check(
    pause_identity.status == "PAUSED",
    "Paused status retained",
)

check(
    pause_identity.geometry_identity == fourth.geometry_identity,
    "PAUSE preserves route geometry",
)

check(
    pause_identity.optimization_identity == fourth.optimization_identity,
    "PAUSE preserves optimization identity",
)

resumed = deepcopy(paused)

resumed["status"] = "RUNNING"

resume_identity = extract_route_identity(
    resumed,
    generation,
)

check(
    resume_identity == fourth,
    "RESUME restores equivalent running identity",
)


group("Mission generation isolation")

replacement = extract_route_identity(
    state,
    generation + 1,
)

check(
    replacement.generation == 8,
    "New generation retained",
)

check(
    replacement.optimization_identity != first.optimization_identity,
    "Equal counters in new generation remain distinct",
)

check(
    replacement.revision_identity != first.revision_identity,
    "New mission revision identity distinct",
)

check(
    replacement.geometry_identity == first.geometry_identity,
    "Identical geometry does not imply identical mission",
)


group("Inactive state clearing")

for status in sorted(INACTIVE_STATES):

    inactive = deepcopy(activated)

    inactive["status"] = status

    identity = extract_route_identity(
        inactive,
        generation,
    )

    check(
        identity.status == status,
        f"{status}: status retained",
    )

    check(
        not identity.visible,
        f"{status}: route hidden",
    )

    check(
        identity.geometry_identity == (),
        f"{status}: stale geometry excluded",
    )

    check(
        identity.position is None,
        f"{status}: stale position excluded",
    )

    check(
        identity.targets == (),
        f"{status}: stale targets excluded",
    )

    check(
        identity.optimization_identity is None,
        f"{status}: active optimization identity cleared",
    )

    check(
        identity.revision_identity is None,
        f"{status}: active revision identity cleared",
    )

    minimal = extract_route_identity(
        {
            "simulation_only": True,
            "status": status,
        },
        generation,
    )

    check(
        minimal == identity,
        f"{status}: minimal snapshot supported",
    )


group("Invalid metadata rejection")

for invalid in (-1, True, 1.5, None, "7"):

    rejected(
        state,
        invalid,
        f"Invalid generation {invalid!r} rejected",
    )

for key in (
    "mission_version",
    "route_activations",
    "waypoint_index",
    "waypoint_count",
):

    for invalid in (-1, True, 1.5, None, "1"):

        bad = deepcopy(state)

        bad[key] = invalid

        rejected(
            bad,
            generation,
            f"Invalid {key}={invalid!r} rejected",
        )

    bad = deepcopy(state)

    del bad[key]

    rejected(
        bad,
        generation,
        f"Missing {key} rejected",
    )

bad = deepcopy(state)

bad["waypoint_index"] = 3

rejected(
    bad,
    generation,
    "Waypoint index beyond count rejected",
)

for invalid in (
    -1,
    float("nan"),
    float("inf"),
    True,
    None,
    "0",
):

    bad = deepcopy(state)

    bad["time_s"] = invalid

    rejected(
        bad,
        generation,
        f"Invalid simulation time {invalid!r} rejected",
    )


group("Invalid geometry and safety inputs")

for invalid in (
    float("nan"),
    float("inf"),
    float("-inf"),
    True,
    None,
    "0",
):

    bad = deepcopy(state)

    bad["vessel"]["x"] = invalid

    rejected(
        bad,
        generation,
        f"Invalid vessel coordinate {invalid!r} rejected",
    )

    bad = deepcopy(state)

    bad["remaining_route"] = [
        [invalid, 0.0],
    ]

    rejected(
        bad,
        generation,
        f"Invalid route coordinate {invalid!r} rejected",
    )

for invalid in (
    None,
    "route",
    1,
    [[1.0]],
    [[1.0, 2.0, 3.0]],
):

    bad = deepcopy(state)

    bad["remaining_route"] = invalid

    rejected(
        bad,
        generation,
        f"Malformed route {invalid!r} rejected",
    )

for invalid in (
    False,
    None,
    1,
    "true",
):

    bad = deepcopy(state)

    bad["simulation_only"] = invalid

    rejected(
        bad,
        generation,
        f"Invalid simulation flag {invalid!r} rejected",
    )

for invalid in (
    None,
    "UNKNOWN",
    [],
):

    bad = deepcopy(state)

    bad["status"] = invalid

    rejected(
        bad,
        generation,
        f"Invalid mission status {invalid!r} rejected",
    )

rejected(
    None,
    generation,
    "Non-mapping snapshot rejected",
)

bad = deepcopy(state)

bad["vessel"] = None

rejected(
    bad,
    generation,
    "Missing vessel rejected",
)


group("Immutability and empty active route")

mutable = deepcopy(state)

identity = extract_route_identity(
    mutable,
    generation,
)

mutable["remaining_route"][0][0] = 999.0

mutable["vessel"]["x"] = 999.0

check(
    identity.targets == first.targets,
    "Source mutation cannot change extracted targets",
)

check(
    identity.position == first.position,
    "Source mutation cannot change extracted position",
)

try:
    identity.generation = 100
except FrozenInstanceError:
    check(True, "Route identity is immutable")
else:
    raise AssertionError(
        "Route identity unexpectedly mutable"
    )

empty = deepcopy(state)

empty["remaining_route"] = []

empty_identity = extract_route_identity(
    empty,
    generation,
)

check(
    not empty_identity.visible,
    "Empty active route hidden",
)

check(
    empty_identity.geometry_identity == (),
    "Empty active route has no displayed geometry",
)

check(
    empty_identity.optimization_identity == first.optimization_identity,
    "Empty route does not invent an activation",
)

check(
    groups == 12,
    "All twelve experiment groups executed",
)

summary = {
    "stage": "F5.3B",
    "experiment_groups": groups,
    "passed_assertions": passed,
    "synthetic_snapshots": True,
    "actual_mpc_activation_tested": False,
    "actual_qgc_tested": False,
    "existing_production_files_modified": 0,
    "new_production_modules": 1,
}

output = Path(
    os.environ["SAILWINT_ROUTE_IDENTITY_EVIDENCE"]
)

(output / "identity_metrics.json").write_text(
    json.dumps(summary, indent=2),
    encoding="utf-8",
)

print("\n========== IDENTITY METRICS ==========")
print(json.dumps(summary, indent=2))

print(f"\nEXPERIMENT GROUPS: {groups} / 12")
print(f"PASSED: {passed} / {passed}")
