# drone_control.py
from dronekit import connect, VehicleMode, LocationGlobalRelative
import time
import math


def connect_vehicle(conn_str='udp:127.0.0.1:14550'):
    """
    Connect to vehicle and return the vehicle object.
    """
    print("Connecting to vehicle on:", conn_str)
    vehicle = connect(conn_str, wait_ready=True)
    return vehicle


def arm_and_takeoff(vehicle, target_alt):
    """
    Arms vehicle and fly to target_alt meters AGL.
    """
    print("Basic pre-arm checks")
    while not vehicle.is_armable:
        print(" Waiting for vehicle to initialise...")
        time.sleep(1)

    print("Arming motors")
    vehicle.mode = VehicleMode("GUIDED")
    vehicle.armed = True

    while not vehicle.armed or vehicle.mode.name != "GUIDED":
        print(" Waiting for arming... mode=", vehicle.mode.name,
              " armed=", vehicle.armed)
        time.sleep(1)

    print("Taking off to", target_alt, "m")
    vehicle.simple_takeoff(target_alt)

    while True:
        alt = vehicle.location.global_relative_frame.alt
        print(" Altitude:", alt)
        if alt >= target_alt * 0.95:
            print("Reached target altitude")
            break
        time.sleep(1)


def goto_relative(vehicle, north_m, east_m):
    """
    Move the drone by a relative offset in meters.
    +north_m: forward (north); -north_m: back (south)
    +east_m:  right (east);   -east_m:  left (west)
    """
    loc = vehicle.location.global_relative_frame

    d_lat = north_m / 111320.0
    d_lon = east_m / (111320.0 * math.cos(math.radians(loc.lat)))

    target = LocationGlobalRelative(
        loc.lat + d_lat,
        loc.lon + d_lon,
        loc.alt
    )

    print(f"goto_relative: north={north_m}m east={east_m}m -> {target}")
    vehicle.simple_goto(target)


def land_and_close(vehicle):
    """
    Land the vehicle and close the connection.
    """
    print("Landing...")
    vehicle.mode = VehicleMode("LAND")
    while vehicle.armed:
        print(" Waiting for landing, alt=",
              vehicle.location.global_relative_frame.alt)
        time.sleep(2)
    print("Landed. Closing vehicle.")
    vehicle.close()
