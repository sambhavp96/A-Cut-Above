# A Cut Above: Drone Control and Obstacle Avoidance

A Cut Above is a prototype for an autonomous lawn-mapping drone, built as a team course project for Software Design and Evolution in the MS in Software Engineering program at Villanova University, December 2025.

This repository holds my part of the project: flight control, obstacle detection and automatic avoidance. The team's full prototype also included lawn mapping, which is not in this repository.

The original repository is no longer available. This code was re-uploaded from a saved copy, so the commit history does not show how it was developed.

## What it does

- Connects to a simulated ArduCopter drone, arms it, takes off and lands
- Flies set movements: north, south, east and west
- Detects objects in a recorded video with YOLOv8
- Estimates how far away each object is from the height of its bounding box
- Labels each object as moving or still, with a larger safe distance for moving ones (20 m) than still ones (5 m)
- Tells the drone to back off 3 m when something is too close

## How it works

| File | Purpose |
|---|---|
| `main_controller.py` | Runs detection on the video, estimates distance and triggers avoidance |
| `drone_control.py` | Connect, take off, move by an offset, land |
| `drone_movement_directions.py` | Standalone flight test: take off, move in four directions, land |

## Tech stack

Python, DroneKit, pymavlink, ArduPilot SITL (ArduCopter), YOLOv8 (Ultralytics), OpenCV

## Running it

You need Ubuntu with [ArduPilot SITL](https://ardupilot.org/dev/docs/building-setup-linux.html) built.

1. Start the simulator:

   ```bash
   cd ~/ardupilot/ArduCopter
   ../Tools/autotest/sim_vehicle.py -v ArduCopter -f quad --console --map
   ```

2. Install the Python packages:

   ```bash
   pip install dronekit pymavlink ultralytics opencv-python
   ```

3. Run the flight test:

   ```bash
   python drone_movement_directions.py
   ```

4. Run the avoidance demo. The sample video is not included, so set `VIDEO_PATH` in `main_controller.py` to a video of your own first:

   ```bash
   python main_controller.py
   ```

Both scripts connect to the simulator at `127.0.0.1:14550`.

## Limitations

- The drone is simulated, and the video is a recording rather than a live drone camera, so the drone's movement does not change what the detector sees.
- Distances are rough. The estimate assumes every object is 1.7 m tall and uses a focal length that was not calibrated.
- Backing off always means moving south, whichever way the drone is facing.
