
import math
from pymavlink import mavutil


class MissionReceiver:

    def __init__(self, connection):
        self.connection = connection
        self.expected_count = 0
        self.items = []
        self.waypoints = []
        self.receiving = False
        self.upload_source = None
        self.pending = []

    def handle_message(self, message):

        mav = self.connection.mav
        msg_type = message.get_type()

        system = message.get_srcSystem()
        component = message.get_srcComponent()

        mission_type = getattr(message, "mission_type", 0)
        if getattr(message, "target_system", 42) not in (0, 42) or getattr(message, "target_component", 1) not in (0, 1):
            return

        # ==========================================
        # 1. GEOFENCE AND RALLY POINT HANDLING
        # ==========================================

        if mission_type in (1, 2):

            if msg_type == "MISSION_COUNT":

                if message.count == 0:

                    mav.mission_ack_send(
                        system,
                        component,
                        mavutil.mavlink.MAV_MISSION_ACCEPTED,
                        mission_type
                    )

                    print(
                        f"Empty mission type {mission_type} accepted"
                    )

                else:

                    mav.mission_ack_send(
                        system,
                        component,
                        mavutil.mavlink.MAV_MISSION_UNSUPPORTED,
                        mission_type
                    )

            elif msg_type == "MISSION_REQUEST_LIST":

                mav.mission_count_send(
                    system,
                    component,
                    0,
                    mission_type
                )

            return

        if mission_type != 0:
            return

        # ==========================================
        # 2. RECEIVE MISSION COUNT
        # ==========================================

        if msg_type == "MISSION_COUNT":

            self.expected_count = message.count
            self.pending = []
            self.upload_source = (system, component)
            self.receiving = True

            print(f"\nIncoming mission: {message.count} items")

            if self.expected_count == 0:

                self.waypoints = []
                self.items = []
                self.receiving = False

                mav.mission_ack_send(
                    system,
                    component,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED,
                    0
                )

                return

            print(
                f"Requesting waypoint 0 from "
                f"system {system}, component {component}"
            )

            mav.mission_request_int_send(
                system,
                component,
                0,
                0
            )

            print("MISSION_REQUEST_INT sent")

        # ==========================================
        # 3. RECEIVE INDIVIDUAL MISSION ITEMS
        # ==========================================

        elif msg_type == "MISSION_ITEM_INT":

            if not self.receiving or self.upload_source != (system, component):
                return

            # Request the correct sequence if necessary
            if message.seq != len(self.pending):

                mav.mission_request_int_send(
                    system,
                    component,
                    len(self.pending),
                    0
                )

                return

            self.pending.append(message)

            print(
                f"Received item {message.seq}: "
                f"command={message.command}"
            )

            # Request the next mission item
            if len(self.pending) < self.expected_count:

                mav.mission_request_int_send(
                    system,
                    component,
                    len(self.pending),
                    0
                )

            # All mission items received
            else:

                M = mavutil.mavlink
                valid_frames = (0, 3, 5, 6, 10, 11)
                for item in self.pending:
                    if item.command != M.MAV_CMD_NAV_WAYPOINT or item.frame not in valid_frames or not (-900000000 <= item.x <= 900000000 and -1800000000 <= item.y <= 1800000000):
                        self.receiving = False
                        mav.mission_ack_send(system, component, M.MAV_MISSION_UNSUPPORTED, 0)
                        print("Mission rejected: only global navigation waypoints supported")
                        return
                self.items = list(self.pending)
                self.waypoints = [(item.x / 1e7, item.y / 1e7) for item in self.items]

                mav.mission_ack_send(
                    system,
                    component,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED,
                    0
                )

                self.receiving = False

                print("\nMISSION UPLOAD SUCCESSFUL")
                print("=" * 50)

                for i, (lat, lon) in enumerate(
                    self.waypoints, start=1
                ):

                    print(
                        f"WP {i}: {lat:.8f}, {lon:.8f}"
                    )

        # ==========================================
        # 4. HANDLE MISSION DOWNLOAD REQUEST
        # ==========================================

        elif msg_type == "MISSION_CLEAR_ALL":
            self.items = []
            self.waypoints = []
            self.receiving = False
            mav.mission_ack_send(system, component, mavutil.mavlink.MAV_MISSION_ACCEPTED, 0)

        elif msg_type == "MISSION_REQUEST_LIST":

            mav.mission_count_send(
                system,
                component,
                len(self.items),
                0
            )

        # ==========================================
        # 5. SEND REQUESTED MISSION ITEM
        # ==========================================

        elif msg_type == "MISSION_REQUEST_INT":

            if 0 <= message.seq < len(self.items):

                item = self.items[message.seq]

                mav.mission_item_int_send(
                    system,
                    component,
                    item.seq,
                    item.frame,
                    item.command,
                    item.current,
                    item.autocontinue,
                    item.param1,
                    item.param2,
                    item.param3,
                    item.param4,
                    item.x,
                    item.y,
                    item.z,
                    0
                )

