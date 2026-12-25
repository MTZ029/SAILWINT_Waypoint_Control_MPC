import math
import os
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"

from pymavlink import mavutil
from wind_service import WindService
from telemetry_logger import TelemetryLogger
from mission_protocol import MissionReceiver
from mission_reader import load_mission

from navigation_controller import (
    calculate_distance,
    calculate_bearing,
    calculate_rudder,
    WAYPOINT_RADIUS,
    EARTH_RADIUS
)

# ==========================================
# SIMULATION PARAMETERS
# ==========================================

NAV_MODE = os.getenv("SAILWINT_NAV_MODE", "CLASSIC").upper()
if NAV_MODE not in ("CLASSIC", "MPC"):
    raise ValueError("SAILWINT_NAV_MODE must be CLASSIC or MPC")
if NAV_MODE == "MPC":
    from coordinate_transform import LocalCoordinateFrame
    from mission_planner import MissionConfig
    from incremental_vessel_controller import IncrementalVesselController
    from vessel_worker import VesselWorker
    from mission_weather_worker import MissionWeatherWorker
    from mission_weather_manager import validate_forecast_freshness
    from weather_provider import WeatherProvider
    from mpc_route_transmitter import MPCRouteTransmitter
    from automatic_mission_analysis import AutomaticMissionAnalysis
    from uuid import uuid4

SPEED = 2.0
DT = 1.0
TURN_GAIN = 0.4

# Accelerate simulation by 10 times
SIMULATION_FACTOR = 10

# ==========================================
# INITIAL VESSEL STATE
# ==========================================

mission_file = Path(__file__).with_name(
    "test_mission.plan"
)

latitude, longitude, _ = load_mission(mission_file)

# Initial fallback only; a successful QGC mission upload replaces this Home.
home_latitude, home_longitude = latitude, longitude
heading = 270.0
speed = 0.0
rudder = 0.0

waypoints = []
waypoint_index = 0
mission_active = False
last_uploaded_mission = None

# ArduPilot Rover mode IDs; simulated state only.
MODE_HOLD = 4
MODE_AUTO = 10
MODE_RTL = 11
MODE_GUIDED = 15

current_mode = MODE_HOLD
armed = False
worker = None
frame = None
mpc_used = False
mpc_state = None
analysis_service = None
analysis_context = None
weather_worker = MissionWeatherWorker() if NAV_MODE == "MPC" else None
weather_generation = None
weather_result = None
weather_config = None
weather_frame = None
weather_provider = None
weather_id = None
weather_pending = False

route_transmitter = (
    MPCRouteTransmitter()
    if NAV_MODE == "MPC"
    else None
)
# ==========================================
# MAVLINK CONNECTION
# ==========================================

connection = mavutil.mavlink_connection(
    "udpin:127.0.0.1:14551",
    source_system=42,
    source_component=1
)

connection.clients.add(("127.0.0.1", 14550))

connection.clients_last_alive[
    ("127.0.0.1", 14550)
] = time.time()

mission_receiver = MissionReceiver(connection)

# Minimal simulated Rover parameters, not real hardware configuration.
SIM_PARAMS = {"SYSID_THISMAV": 42, "FRAME_CLASS": 2, "ARMING_CHECK": 1}
M = mavutil.mavlink


def send_parameter(name):
    names = list(SIM_PARAMS)
    connection.mav.param_value_send(
        name.encode("ascii"), float(SIM_PARAMS[name]),
        M.MAV_PARAM_TYPE_REAL32, len(names), names.index(name))


def send_home():
    connection.mav.home_position_send(
        int(home_latitude * 1e7), int(home_longitude * 1e7),
        0, 0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0],
        0.0, 0.0, 0.0)


def send_extended_state():
    # Surface vessel: never report an airborne state.
    connection.mav.extended_sys_state_send(
        M.MAV_VTOL_STATE_UNDEFINED, M.MAV_LANDED_STATE_ON_GROUND)


def send_version():
    # Advertise only the mission protocol capabilities used here.
    connection.mav.autopilot_version_send(
        M.MAV_PROTOCOL_CAPABILITY_MISSION_INT | M.MAV_PROTOCOL_CAPABILITY_MAVLINK2,
        0, 0, 0, 0, [0]*8, [0]*8, [0]*8, 0, 0, 0)


def weather_ready():
    if NAV_MODE != "MPC" or mpc_used:
        return True
    if weather_result is None:
        return False
    try:
        if weather_result["mode"] == "LIVE":
            validate_forecast_freshness(weather_result["forecast_grid"], time.time())
        return True
    except ValueError:
        return False

def weather_notice(text):
    print(text)
    connection.mav.statustext_send(M.MAV_SEVERITY_INFO, text.encode("ascii", errors="replace")[:50])

def send_health():
    # Simulated sensors and pre-arm checks; no physical hardware is involved.
    sensors = (M.MAV_SYS_STATUS_SENSOR_3D_GYRO |
               M.MAV_SYS_STATUS_SENSOR_3D_ACCEL |
               M.MAV_SYS_STATUS_SENSOR_GPS |
               M.MAV_SYS_STATUS_PREARM_CHECK)
    healthy = sensors if waypoints and not mission_receiver.receiving and weather_ready() else sensors & ~M.MAV_SYS_STATUS_PREARM_CHECK
    battery = int(mpc_state['soc']) if NAV_MODE == 'MPC' and mpc_state else -1
    connection.mav.sys_status_send(sensors, sensors, healthy,
        0, 65535, -1, battery, 0, 0, 0, 0, 0, 0)


print("MAVLink protocol:",
      mavutil.mavlink.WIRE_PROTOCOL_VERSION)

print("=" * 60)
print("SAILWINT AUTONOMOUS NAVIGATION SIMULATOR")
print("=" * 60)
print("Waiting for mission upload from QGroundControl...")
print("SIMULATION ONLY - No physical actuators connected")
print("=" * 60)

last_telemetry = 0.0
last_navigation = time.monotonic()

# Weather worker is independent of navigation and MAVLink sending.
print("NAVIGATION MODE:", NAV_MODE)
wind_service = WindService() if NAV_MODE == 'CLASSIC' else None
if wind_service:
    wind_service.start()
else:
    print("MPC: mission weather provider; multiple destinations; HOLD pauses; RTL unavailable")
telemetry_logger = TelemetryLogger()

try:

    if NAV_MODE == "MPC":
        analysis_service = AutomaticMissionAnalysis(
            output_root="data/mission_analysis"
        )

        print("AUTOMATIC MISSION ANALYSIS ENABLED")

    while True:

        now = time.monotonic()

        # ==================================
        # 1. RECEIVE MAVLINK MESSAGES
        # ==================================

        while True:

            try:
                message = connection.recv_match(
                    blocking=False
                )

            except ConnectionResetError:
                print("Temporary UDP interruption.")
                break

            if message is None:
                break

            message_type = message.get_type()

            if message_type in (
                "COMMAND_LONG",
                "COMMAND_INT",
                "SET_MODE",
                "PARAM_REQUEST_LIST",
                "PARAM_REQUEST_READ"
                ):
                print("CONTROL RX:", message)

            if message_type.startswith("MISSION"):
                print("MAVLink RX:", message)

            if message_type == "BAD_DATA":
                continue

            # Respond to QGC's initial parameter download.
            if message_type in ("PARAM_REQUEST_LIST", "PARAM_REQUEST_READ"):
                if message.target_system in (0, 42) and message.target_component in (0, 1):
                    if message_type == "PARAM_REQUEST_LIST":
                        for name in SIM_PARAMS:
                            send_parameter(name)
                    else:
                        idx = message.param_index
                        name = message.param_id
                        if isinstance(name, bytes):
                            name = name.decode("ascii", errors="ignore")
                        name = name.rstrip("\x00")
                        if 0 <= idx < len(SIM_PARAMS):
                            name = list(SIM_PARAMS)[idx]
                        if name in SIM_PARAMS:
                            send_parameter(name)
                continue

            if message_type.startswith("MISSION") and (getattr(message, "target_system", 42) not in (0, 42) or getattr(message, "target_component", 1) not in (0, 1)):
                continue

            previous_waypoints = mission_receiver.waypoints

            mission_receiver.handle_message(message)

            # Handle QGC commands without requiring terminal input.
            valid_mission = (
                bool(waypoints) and not mission_receiver.receiving
                and waypoint_index < len(waypoints) and weather_ready()
                and (NAV_MODE == 'CLASSIC' or (not mpc_used or (worker is not None and mpc_state is not None and mpc_state["status"] in ("IDLE", "RUNNING", "PAUSED"))))
            )
            if message_type in ("SET_MODE", "COMMAND_LONG", "COMMAND_INT"):
                # Ignore commands addressed to another simulated vehicle.
                if message.target_system not in (0, 42):
                    continue
                if getattr(message, "target_component", 0) not in (0, 1):
                    continue

                command = getattr(message, "command", None)
                result = mavutil.mavlink.MAV_RESULT_UNSUPPORTED
                if command is not None:
                    print(f"COMMAND RECEIVED: {command}")

                # Support both legacy SET_MODE and command-based mode changes.
                if message_type == "SET_MODE" or command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    requested = int(message.custom_mode if message_type == "SET_MODE" else message.param2)
                    if requested == MODE_RTL and NAV_MODE == "CLASSIC" and armed and not mission_receiver.receiving:
                        # Suspend mission without changing its waypoint index.
                        current_mode = MODE_RTL
                        mission_active = False
                        last_navigation = time.monotonic()
                        result = M.MAV_RESULT_ACCEPTED
                        print("RTL ACCEPTED - RETURNING HOME")
                    elif requested in (MODE_HOLD, MODE_GUIDED, MODE_AUTO) and (NAV_MODE == "CLASSIC" or requested == MODE_HOLD or (requested == MODE_AUTO and (valid_mission or mission_active))):
                        current_mode = requested
                        result = mavutil.mavlink.MAV_RESULT_ACCEPTED
                        # AUTO starts navigation only when armed and a mission exists.
                        mission_active = current_mode == MODE_AUTO and armed and (valid_mission or mission_active)
                        if NAV_MODE == "MPC" and worker is not None and armed and mpc_used:
                            worker.command("resume" if mission_active else "pause")
                        if not mission_active:
                            speed = rudder = 0.0
                        last_navigation = time.monotonic()
                        print(f"MODE CHANGED: {current_mode}")
                    else:
                        result = mavutil.mavlink.MAV_RESULT_DENIED

                elif command == M.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                    # Explicit RTL command uses the same simulated mode.
                    if NAV_MODE == "CLASSIC" and armed and not mission_receiver.receiving:
                        current_mode = MODE_RTL
                        mission_active = False
                        last_navigation = time.monotonic()
                        result = M.MAV_RESULT_ACCEPTED
                        print("RTL ACCEPTED - RETURNING HOME")
                    else:
                        result = M.MAV_RESULT_DENIED

                elif command in (M.MAV_CMD_REQUEST_MESSAGE, M.MAV_CMD_SET_MESSAGE_INTERVAL):
                    msg_id = int(message.param1)
                    # Fixed 1 Hz telemetry: accept only the supported interval.
                    if command == M.MAV_CMD_REQUEST_MESSAGE or message.param2 == 1000000:
                        sender = {242: send_home, 245: send_extended_state,
                                  148: send_version, 1: send_health}.get(msg_id)
                        if sender is not None:
                            sender()
                            result = M.MAV_RESULT_ACCEPTED
                elif command == M.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
                    send_version()
                    result = M.MAV_RESULT_ACCEPTED
                elif command == M.MAV_CMD_GET_HOME_POSITION:
                    send_home()
                    result = M.MAV_RESULT_ACCEPTED

                elif command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    if message.param1 == 1 and valid_mission:
                        armed = True
                        mission_active = current_mode == MODE_AUTO if NAV_MODE == "CLASSIC" else mission_active
                        last_navigation = time.monotonic()
                        result = mavutil.mavlink.MAV_RESULT_ACCEPTED
                        print("SIMULATED VEHICLE ARMED")
                    elif message.param1 == 0:
                        armed = mission_active = False
                        current_mode = MODE_HOLD
                        speed = rudder = 0.0
                        result = mavutil.mavlink.MAV_RESULT_ACCEPTED
                        print("SIMULATED VEHICLE DISARMED")
                    else:
                        result = mavutil.mavlink.MAV_RESULT_DENIED

                elif command == M.MAV_CMD_DO_PAUSE_CONTINUE and NAV_MODE == "MPC":
                    if armed and worker is not None and mpc_used and message.param1 in (0, 1):
                        mission_active = bool(message.param1)
                        current_mode = MODE_AUTO if mission_active else MODE_HOLD
                        worker.command("resume" if mission_active else "pause")
                        result = M.MAV_RESULT_ACCEPTED
                    else:
                        result = M.MAV_RESULT_DENIED

                elif command == mavutil.mavlink.MAV_CMD_MISSION_START:
                    if valid_mission and armed:
                        if NAV_MODE == "MPC" and worker is not None and mpc_used:
                            worker.command("resume")
                        current_mode = MODE_AUTO
                        mission_active = True
                        last_navigation = time.monotonic()
                        result = mavutil.mavlink.MAV_RESULT_ACCEPTED
                        print("MISSION START ACCEPTED - SIMULATED NAVIGATION STARTED")
                    else:
                        result = mavutil.mavlink.MAV_RESULT_DENIED
                        print("Mission start denied: arm and upload a valid mission first")

                # Unsupported commands (including interval requests) are explicitly
                # rejected rather than falsely reporting successful execution.
                # Legacy SET_MODE is confirmed through the next heartbeat instead.
                if command is not None:
                    connection.mav.command_ack_send(
                        command, result, 0, 0,
                        message.get_srcSystem(), message.get_srcComponent()
                    )
                    print(f"COMMAND ACK: {command}, RESULT: {result}")
                # Publish changed mode/arming state on the next loop iteration.
                last_telemetry = 0.0

            # Detect a newly completed mission upload
            if (
                message_type in ("MISSION_ITEM_INT", "MISSION_COUNT", "MISSION_CLEAR_ALL")
                and not mission_receiver.receiving
                and mission_receiver.waypoints
                is not previous_waypoints
            ):

                uploaded = tuple(
                    mission_receiver.waypoints
                )

                # QGC/ArduPilot mission item zero is the planned Home.
                # Update RTL and HOME_POSITION together, without moving the vessel.
                if uploaded:
                    home_latitude, home_longitude = uploaded[0]
                send_home()
                print(f"HOME UPDATED FROM QGC: {home_latitude:.7f}, {home_longitude:.7f}")

                # Only subsequent items are navigation waypoints.
                waypoints = list(uploaded[1:])

                waypoint_index = 0
                current_mode = MODE_HOLD
                armed = False
                mission_active = False
                speed = 0.0
                rudder = 0.0

                last_uploaded_mission = uploaded
                mpc_used = False
                mpc_state = None
                analysis_context = None
                if weather_worker is not None:
                    weather_worker.invalidate()
                    weather_result = weather_provider = None
                    weather_generation = None
                    weather_pending = bool(waypoints)

                print("\n" + "=" * 60)
                print("NEW MISSION RECEIVED")
                print(f"Navigation waypoints: {len(waypoints)}")
                print("=" * 60)

                for i, (lat, lon) in enumerate(
                    waypoints, start=1
                ):
                    print(f"WP {i}: {lat}, {lon}")

                # Wait for a remote start command or local simulation fallback.
                print("Arm and start mission from QGroundControl.")
                mission_active = False
                last_navigation = time.monotonic()

            elif (
                message_type == "MISSION_COUNT"
                and getattr(message, "mission_type", 0) == 0
            ):
                if weather_worker is not None:
                    weather_worker.invalidate()
                    weather_result = weather_provider = None
                    weather_generation = None
                    weather_pending = False
                # Stop and disarm during mission replacement.
                current_mode = MODE_HOLD
                armed = False
                mission_active = False
                speed = 0.0
                rudder = 0.0

        # ==================================
        # 2. NAVIGATION CONTROLLER
        # ==================================
        now = time.monotonic()

        if NAV_MODE == 'MPC':
            if weather_pending and not weather_worker.snapshot()["busy"] and worker is None:
                weather_pending = False
                try:
                    weather_frame = LocalCoordinateFrame(latitude, longitude)
                    points = tuple(weather_frame.gps_to_local(*wp) for wp in waypoints)
                    weather_config = MissionConfig(goal=points[-1], mandatory_waypoints=points)
                    weather_id = uuid4().hex
                    weather_generation = weather_worker.submit(
                        weather_config, origin_latitude=latitude, origin_longitude=longitude,
                        cache_filename=f"data/weather/{weather_id}.json")
                    weather_notice("Mission weather fetching")
                except Exception as exc:
                    weather_notice(f"Weather preparation failed: {exc}")
            if weather_generation is not None and weather_result is None:
                ws = weather_worker.snapshot()
                if ws["generation"] == weather_generation:
                    if ws["status"] == "READY":
                        weather_result = weather_worker.get_result(weather_generation)
                        weather_notice("Mission weather ready: " + weather_result["mode"])
                    elif ws["status"] == "FAILED":
                        weather_notice("Weather failed; reupload mission")
                        print(ws["error"])
                        weather_generation = None
            if weather_result is not None and not mpc_used and not weather_ready():
                weather_result = None
                weather_generation = None
                weather_pending = bool(waypoints) and not mission_receiver.receiving
                armed = mission_active = False
                current_mode = MODE_HOLD
            # Never apply snapshots from a cancelled or replaced mission.
            if worker is not None and (not armed or mission_receiver.receiving or not mpc_used):
                if worker.close(timeout=0):
                    worker = None
                    if mpc_state is not None and mpc_state.get("status") not in ("SUCCESS", "FAILED", "ABORTED"):
                        mpc_state = dict(mpc_state, status="ABORTED", busy=False)
                        analysis_context = None
                speed = rudder = 0.0
            elif worker is not None:
                mpc_state = worker.get_state()
                latitude, longitude = frame.local_to_gps(*mpc_state['position'])
                heading = mpc_state['heading']
                speed = abs(mpc_state['velocity']) if mission_active else 0.0
                rudder = mpc_state['rudder']
                status = mpc_state['status']
                reached = mpc_state.get('waypoint_index', 0)
                while waypoint_index < min(reached, len(waypoints)):
                    waypoint_index += 1
                    connection.mav.mission_item_reached_send(waypoint_index)
                    print(f'QGC WAYPOINT {waypoint_index} REACHED')
                if status in ('SUCCESS', 'FAILED', 'ABORTED'):
                    if status == 'SUCCESS':

                        try:
                            completed = worker.get_completed_mission()
                            if completed is None:
                                raise RuntimeError(
                                    worker.get_recording_error()
                                    or "Completed mission data unavailable"
                                )
                            if analysis_context is None:
                                raise RuntimeError("Missing mission analysis context")
                            if analysis_service is None:
                                raise RuntimeError("Analysis service unavailable")

                            analysis_service.submit(executed_mpc=completed, **analysis_context)
                            print("AUTOMATIC ANALYSIS QUEUED:", analysis_context["mission_id"])
                        except Exception as exc:
                            print("AUTOMATIC ANALYSIS SUBMISSION FAILED:", exc)

                    analysis_context = None
                    print('MPC TERMINAL:', status, mpc_state['reason'], mpc_state)
                    mission_active = armed = False
                    current_mode = MODE_HOLD
                    speed = rudder = 0.0
                    last_telemetry = 0.0
            elif mission_active and armed and not mpc_used:
                mpc_used = True
                try:
                    if weather_result is None:
                        raise RuntimeError("Mission weather not ready")
                    frame = weather_frame
                    config = weather_config
                    points = config.mandatory_waypoints
                    weather_provider = weather_result["provider"]
                    if weather_result["mode"] == "LIVE":
                        epoch = time.time()
                        validate_forecast_freshness(weather_result["forecast_grid"], epoch)
                        weather_provider = WeatherProvider(mode="LIVE", forecast_grid=weather_result["forecast_grid"], mission_start_timestamp=epoch)
                        weather_provider.validate_mission(config)
                        weather_result["mission_start_timestamp"] = epoch
                    import json
                    weather_path = Path("data/weather") / (weather_id + "_context.json")
                    weather_path.parent.mkdir(parents=True, exist_ok=True)
                    weather_path.write_text(json.dumps({"mode": weather_result["mode"], "mission_start_timestamp": weather_result["mission_start_timestamp"], "manual_speed": weather_provider.manual_speed, "manual_direction": weather_provider.manual_direction, "forecast_file": weather_id + ".json" if weather_result["mode"] == "LIVE" else None}, indent=2), encoding="utf-8")

                    controller = IncrementalVesselController(
                        config,
                        reserve=300.0,
                        disturbed=False,
                        wind=weather_provider
                    )

                    controller.heading = heading

                    analysis_context = {
                        "mission_id": weather_id,
                        "wind": weather_provider,
                        "config": config,
                        "initial_heading": heading,
                        "disturbed": False,
                        "reserve": 300.0,
                        "conventional_speed": 2.0,
                        "sample_interval": 1.0
                    }

                    worker = VesselWorker(
                        controller,
                        simulation_rate=SIMULATION_FACTOR,
                        record_mission=True,
                        sample_interval=1.0
                    )

                    mpc_state = worker.get_state()

                    worker.command("start_mission")

                    print(
                        "ENGINEERING RECORDING ENABLED:",
                        analysis_context["mission_id"]
                    )
                    print('MPC START:', points, 'deadline:', config.deadline)
                except Exception as exc:
                    print('MPC START FAILED:', exc)
                    mission_active = armed = False
                    current_mode = MODE_HOLD
            elif mission_active and mpc_used:
                mission_active = armed = False
                current_mode = MODE_HOLD
        elif now - last_navigation >= DT / SIMULATION_FACTOR:

            last_navigation = now

            if (mission_active and waypoint_index < len(waypoints)) or (armed and current_mode == MODE_RTL):

                # RTL uses the latest uploaded planned Home, also reported to QGC.
                returning = current_mode == MODE_RTL
                target_lat, target_lon = (
                    (home_latitude, home_longitude) if returning
                    else waypoints[waypoint_index]
                )

                distance = calculate_distance(
                    latitude,
                    longitude,
                    target_lat,
                    target_lon
                )

                # Check waypoint acceptance radius
                if returning and distance <= WAYPOINT_RADIUS:
                    # Stop at Home without advancing or deleting the mission.
                    current_mode = MODE_HOLD
                    armed = mission_active = False
                    speed = rudder = 0.0
                    print("HOME REACHED - HOLD")
                    last_telemetry = 0.0

                elif distance <= WAYPOINT_RADIUS:

                    print(
                        f"\nWAYPOINT "
                        f"{waypoint_index + 1} REACHED!"
                    )

                    connection.mav.mission_item_reached_send(waypoint_index + 1)
                    waypoint_index += 1

                    if waypoint_index >= len(waypoints):

                        mission_active = False
                        speed = 0.0
                        rudder = 0.0

                        current_mode = MODE_HOLD
                        armed = False
                        print("\nMISSION COMPLETE")
                        print("ALL WAYPOINTS REACHED")
                        print("Rudder: 0 degrees")
                        print("Simulated thrust: OFF")

                else:

                    desired_heading = calculate_bearing(
                        latitude,
                        longitude,
                        target_lat,
                        target_lon
                    )

                    error, rudder = calculate_rudder(
                        heading,
                        desired_heading
                    )

                    # Simplified vessel turning model
                    heading = (
                        heading + TURN_GAIN * rudder * DT
                    ) % 360

                    # Slow near Home to reduce overshoot in the discrete model.
                    speed = min(SPEED, distance / (2 * DT)) if returning else SPEED

                    heading_rad = math.radians(heading)

                    north = (
                        speed * math.cos(heading_rad) * DT
                    )

                    east = (
                        speed * math.sin(heading_rad) * DT
                    )

                    latitude += math.degrees(
                        north / EARTH_RADIUS
                    )

                    longitude += math.degrees(
                        east / (
                            EARTH_RADIUS *
                            math.cos(math.radians(latitude))
                        )
                    )

            else:

                speed = 0.0
                rudder = 0.0

        # ==================================
        # 3. SEND TELEMETRY TO QGROUNDCONTROL
        # ==================================

        if now - last_telemetry >= 1.0:
            if route_transmitter is not None:
                if mpc_state is not None and frame is not None and (
                    (mission_active and armed and worker is not None)
                    or mpc_state.get("status") in (
                        "SUCCESS", "FAILED", "ABORTED"
                    )
                ):
                    route_transmitter.publish(mpc_state, frame)
                else:
                    route_transmitter.clear()

            last_telemetry = now
            timestamp = int(now * 1000) % (2**32)

            # Report actual simulated mode and arming state to QGC.
            base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if armed:
                base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            connection.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_SURFACE_BOAT,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode,
                current_mode,
                mavutil.mavlink.MAV_STATE_ACTIVE if armed else mavutil.mavlink.MAV_STATE_STANDBY
            )

            wind = None
            if wind_service:
                wind_service.publish(connection.mav)
            elif weather_provider is not None and mpc_state is not None:
                try:
                    wind = weather_provider(*mpc_state['position'], mpc_state['time_s'])
                except ValueError as exc:
                    weather_notice(f'Weather unavailable: {exc}')
                    wind = None
                if wind is not None:
                    angle = math.radians(wind['wind_direction_deg'])
                    magnitude = wind['wind_speed_mps']
                    nan = float('nan')
                    connection.mav.wind_cov_send(int(time.time()*1e6), -magnitude*math.cos(angle), -magnitude*math.sin(angle), nan, nan, nan, nan, nan, nan)
                    print(f"MPC {weather_provider.mode} WIND | {magnitude:.2f} m/s FROM {wind['wind_direction_deg']:.1f} deg | t={mpc_state['time_s']:.1f}s | SOC={mpc_state['soc']:.2f}% | busy={mpc_state['busy']}")
            send_health()
            send_home()
            send_extended_state()
            # Report current mission sequence (home is sequence zero).
            if waypoints:
                connection.mav.mission_current_send(min(waypoint_index + 1, len(waypoints)))

            connection.mav.gps_raw_int_send(
                int(time.time() * 1000000),
                3,
                int(latitude * 1e7),
                int(longitude * 1e7),
                0,
                100,
                100,
                int(speed * 100),
                int(heading * 100),
                12
            )

            heading_rad = math.radians(heading)

            vx = int(
                speed * math.cos(heading_rad) * 100
            )

            vy = int(
                speed * math.sin(heading_rad) * 100
            )

            connection.mav.global_position_int_send(
                timestamp,
                int(latitude * 1e7),
                int(longitude * 1e7),
                0,
                0,
                vx,
                vy,
                0,
                int(heading * 100)
            )

            connection.mav.vfr_hud_send(
                0.0,
                speed,
                int(heading),
                0,
                0.0,
                0.0
            )

            yaw = math.radians(
                (heading + 180) % 360 - 180
            )

            connection.mav.attitude_send(
                timestamp,
                0.0,
                0.0,
                yaw,
                0.0,
                0.0,
                0.0
            )

            # Reset target fields when stationary; do not log an old target.
            distance = desired_heading = error = None
            if (mission_active and waypoint_index < len(waypoints)) or (armed and current_mode == MODE_RTL):

                # RTL uses the latest uploaded planned Home, also reported to QGC.
                returning = current_mode == MODE_RTL
                target_lat, target_lon = (
                    (home_latitude, home_longitude) if returning
                    else waypoints[waypoint_index]
                )

                distance = calculate_distance(
                    latitude,
                    longitude,
                    target_lat,
                    target_lon
                )

                desired_heading = calculate_bearing(
                    latitude,
                    longitude,
                    target_lat,
                    target_lon
                )

                error, _ = calculate_rudder(
                    heading,
                    desired_heading
                )

                print(
                    ("RTL | " if returning else f"WP: {waypoint_index + 1}/{len(waypoints)} | ") +
                    f"Distance: {distance:.1f} m | "
                    f"Heading: {heading:.1f} | "
                    f"Target: {desired_heading:.1f} | "
                    f"Error: {error:.1f} | "
                    f"Rudder: {rudder:.1f}"
                )

            else:

                print("Vessel stationary - waiting")

            # Record local telemetry without changing navigation or wind publishing.
            if wind_service:
                wind_data, wind_status = wind_service.snapshot()
            else:
                wind_data = wind
                wind_status = 'MPC_' + weather_provider.mode if wind_data else 'MPC_WAITING'
                telemetry_logger.record(
                wind_data, wind_status, latitude_deg=latitude, longitude_deg=longitude,
                speed_mps=speed, heading_deg=heading, desired_heading_deg=desired_heading,
                heading_error_deg=error, rudder_deg=rudder, distance_m=distance,
                waypoint_index=waypoint_index + 1 if waypoints and waypoint_index < len(waypoints) and current_mode != MODE_RTL else None,
                mode={MODE_HOLD: "HOLD", MODE_AUTO: "AUTO", MODE_RTL: "RTL", MODE_GUIDED: "GUIDED"}.get(current_mode, str(current_mode)),
                armed=armed)

        time.sleep(0.1)

except KeyboardInterrupt:

    print("\nSimulation stopped by user.")

finally:

    if route_transmitter is not None:
        route_transmitter.close()

    telemetry_logger.close()

    if worker is not None:
        worker.close(timeout=0.2)

    if weather_worker is not None:
        weather_worker.shutdown()

    if wind_service:
        wind_service.close()

    connection.close()

    if analysis_service is not None:
        print(
            "Waiting for pending mission analysis jobs..."
        )

        analysis_service.close(wait=True)

        print("Mission analysis service closed.")
