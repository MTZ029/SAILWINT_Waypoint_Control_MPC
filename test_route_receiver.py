"""Temporary SAILWINT MPC route monitoring tool."""

import socket
import json

HOST = "127.0.0.1"
PORT = 14560

receiver = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM
)

receiver.bind((HOST, PORT))

print("=" * 65)
print("SAILWINT LIVE MPC ROUTE MONITOR")
print(f"Listening on {HOST}:{PORT}")
print("=" * 65)

try:

    while True:

        data, address = receiver.recvfrom(8192)

        message = json.loads(data.decode("utf-8"))

        route = message["route"]

        print("\n" + "-" * 65)

        print(f"Sequence: {message['sequence']}")
        print(f"Status: {message['status']}")
        print(f"Simulation time: {message['time_s']:.1f} s")
        print(f"MPC solves: {message['solves']}")
        print(f"Route points: {len(route)}")

        if route:

            for index, point in enumerate(route):

                print(
                    f"Point {index}: "
                    f"{point['latitude']:.8f}, "
                    f"{point['longitude']:.8f}"
                )

        else:

            print("NO ACTIVE MPC ROUTE")

except KeyboardInterrupt:

    print("\nRoute monitor stopped.")

finally:

    receiver.close()