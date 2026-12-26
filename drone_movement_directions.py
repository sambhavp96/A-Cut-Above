from dronekit import connect, VehicleMode, LocationGlobalRelative
import time
from pymavlink import mavutil


def arm_and_takeoff(target_altitude):
    print("Basic pre-arm checks")
    while not vehicle.is_armable:
        print(" Waiting for vehicle to initialise...")
        time.sleep(1)

    print("Arming motors")
    vehicle.mode = VehicleMode("GUIDED")
    vehicle.armed = True

    while not vehicle.armed:
        print(" Waiting for arming...")
        time.sleep(1)

    print("Taking off!")
    vehicle.simple_takeoff(target_altitude)

    while True:
        alt = vehicle.location.global_relative_frame.alt
        print(" Altitude:", alt)
        if alt >= target_altitude * 0.95:
            print("Reached target altitude")
            break
        time.sleep(1)


# -------------------------
# SEND VELOCITY COMMANDS
# -------------------------
def send_ned_velocity(vx, vy, vz, duration):
    """ Move with velocity in NED frame """
    msg = vehicle.message_factory.set_position_target_local_ned_encode(
        0,       # time_boot_ms
        0, 0,    # target system, target component
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,  # NED FRAME
        0b0000111111000111,  # velocity enabled
        0, 0, 0,  # position
        vx, vy, vz,  # velocity (m/s)
        0, 0, 0,     # acceleration
        0, 0,
    )

    for _ in range(duration):
        vehicle.send_mavlink(msg)
        time.sleep(1)


# --------------------------
# MAIN PROGRAM STARTS HERE
# --------------------------
print("Connecting to vehicle...")
vehicle = connect('127.0.0.1:14550', wait_ready=True)

# Take off to 10 meters
arm_and_takeoff(10)

print("Hovering...")
time.sleep(2)

speed = 1  # m/s
distance = 1.5  # meters → approx 5 ft
duration = int(distance / speed)  # seconds of movement

print("\n--- Moving Forward (North) ---")
send_ned_velocity(speed, 0, 0, duration)

print("\n--- Moving Backward (South) ---")
send_ned_velocity(-speed, 0, 0, duration)

print("\n--- Moving Right (East) ---")
send_ned_velocity(0, speed, 0, duration)

print("\n--- Moving Left (West) ---")
send_ned_velocity(0, -speed, 0, duration)

print("\n--- All movements complete, landing ---")
vehicle.mode = VehicleMode("LAND")

while vehicle.armed:
    print(" Altitude:", vehicle.location.global_relative_frame.alt)
    time.sleep(1)

print("Landed & Disarmed.")
vehicle.close()
