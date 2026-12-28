"""Simulation-only route identity for advanced MPC visualization."""

import math

from collections.abc import Mapping
from dataclasses import dataclass
from numbers import Real


ACTIVE_STATES = frozenset({
    "RUNNING",
    "PAUSED",
})

INACTIVE_STATES = frozenset({
    "IDLE",
    "PREPARING",
    "READY",
    "STARTING",
    "REPLACING",
    "CLEARING",
    "RETIRING",
    "SUCCESS",
    "FAILED",
    "ABORTED",
    "ERROR",
    "CLOSING",
    "CLOSED",
})


def _integer(value, name):

    if (
        isinstance(value, bool)
        or not isinstance(value, int)
        or value < 0
    ):
        raise ValueError(
            f"{name} must be a nonnegative integer"
        )

    return value


def _finite(value, name):

    if (
        isinstance(value, bool)
        or not isinstance(value, Real)
    ):
        raise ValueError(
            f"{name} must be a finite number"
        )

    try:
        result = float(value)
    except (OverflowError, ValueError):
        raise ValueError(
            f"{name} must be a finite number"
        ) from None

    if not math.isfinite(result):
        raise ValueError(
            f"{name} must be a finite number"
        )

    return result


def _point(value, name):

    if (
        not isinstance(value, (tuple, list))
        or len(value) != 2
    ):
        raise ValueError(
            f"{name} must contain exactly two coordinates"
        )

    return (
        _finite(value[0], f"{name}.x"),
        _finite(value[1], f"{name}.y"),
    )


@dataclass(frozen=True, slots=True)
class RouteIdentity:

    generation: int

    mission_version: int | None

    route_activations: int | None

    waypoint_index: int | None

    time_s: float | None

    status: str

    position: tuple | None

    targets: tuple

    @property
    def visible(self):

        return (
            self.status in ACTIVE_STATES
            and self.position is not None
            and bool(self.targets)
        )

    @property
    def optimization_identity(self):

        if self.route_activations is None:
            return None

        return (
            self.generation,
            self.route_activations,
        )

    @property
    def revision_identity(self):

        if self.mission_version is None:
            return None

        return (
            self.generation,
            self.mission_version,
        )

    @property
    def geometry_identity(self):

        if not self.visible:
            return ()

        return (
            self.position,
            *self.targets,
        )


def extract_route_identity(snapshot, generation):
    """Extract immutable identity without modifying the snapshot.

    Inactive states deliberately expose no route geometry.
    Missing active-state metadata is rejected rather than invented.
    """

    generation = _integer(
        generation,
        "generation",
    )

    if not isinstance(snapshot, Mapping):
        raise ValueError("Snapshot must be a mapping")

    if snapshot.get("simulation_only") is not True:
        raise ValueError(
            "Only simulation snapshots are supported"
        )

    status = snapshot.get("status")

    if (
        not isinstance(status, str)
        or status not in ACTIVE_STATES | INACTIVE_STATES
    ):
        raise ValueError("Unsupported mission status")

    if status in INACTIVE_STATES:

        return RouteIdentity(
            generation=generation,
            mission_version=None,
            route_activations=None,
            waypoint_index=None,
            time_s=None,
            status=status,
            position=None,
            targets=(),
        )

    version = _integer(
        snapshot.get("mission_version"),
        "mission_version",
    )

    activations = _integer(
        snapshot.get("route_activations"),
        "route_activations",
    )

    index = _integer(
        snapshot.get("waypoint_index"),
        "waypoint_index",
    )

    count = _integer(
        snapshot.get("waypoint_count"),
        "waypoint_count",
    )

    if index > count:
        raise ValueError(
            "Waypoint index exceeds waypoint count"
        )

    time_s = _finite(
        snapshot.get("time_s"),
        "time_s",
    )

    if time_s < 0:
        raise ValueError(
            "Simulation time cannot be negative"
        )

    vessel = snapshot.get("vessel")

    if not isinstance(vessel, Mapping):
        raise ValueError("Missing vessel state")

    position = _point(
        (vessel.get("x"), vessel.get("y")),
        "position",
    )

    route = snapshot.get("remaining_route")

    if not isinstance(route, (list, tuple)):
        raise ValueError(
            "Remaining route must be a sequence"
        )

    targets = tuple(
        _point(point, f"route[{i}]")
        for i, point in enumerate(route)
    )

    return RouteIdentity(
        generation=generation,
        mission_version=version,
        route_activations=activations,
        waypoint_index=index,
        time_s=time_s,
        status=status,
        position=position,
        targets=targets,
    )
