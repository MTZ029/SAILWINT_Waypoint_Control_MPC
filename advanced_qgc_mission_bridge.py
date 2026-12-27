"""Convert a completed receiver upload; no sockets or lifecycle side effects."""
from dataclasses import dataclass
from advanced_qgc_mission import MissionConfig, gps
from async_optimization_worker import WindSnapshot

@dataclass(frozen=True)
class UploadedMission:
    planned_home: tuple
    config: MissionConfig

def convert_upload(uploaded, *, vessel_position, initial_soc, initial_speed_mps,
                   deadline_s, wind_mode, wind_speed, wind_direction):
    """Existing receiver supplies degrees, with planned Home at index zero."""
    points = tuple(gps(point) for point in uploaded)
    if len(points) < 2:
        raise ValueError('Mission requires planned Home and at least one waypoint')
    if wind_mode != 'MANUAL':
        raise ValueError('Advanced mode currently requires MANUAL wind')
    config = MissionConfig(origin=vessel_position, waypoints=points[1:],
                           deadline_s=deadline_s,
                           wind=WindSnapshot(wind_speed, wind_direction),
                           initial_soc=initial_soc, initial_speed_mps=initial_speed_mps)
    return UploadedMission(points[0], config)
