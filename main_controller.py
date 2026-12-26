from ultralytics import YOLO
import cv2
import math

import drone_control   # NEW: DroneKit helper module


# ---------- CONFIG ----------

VIDEO_PATH = "lawn_drone_sample.mp4"  # change to your video

KNOWN_HEIGHT_M = 1.7        # for distance estimate
FOCAL_PIXELS = 800.0        # tune later

SAFE_MOVING_M = 20.0        # separation for moving objects (m)
SAFE_STATIC_M = 5.0         # separation for static objects (m)

MOTION_THRESH = 5.0         # pixels/frame to call an object "moving"

DISPLAY_W = 640             # resized window width
DISPLAY_H = 360             # resized window height

BACKOFF_METERS = 3.0        # how far to move back when too close
COOLDOWN_FRAMES = 60        # wait frames between avoidance moves

FRAME_SKIP = 100

# ----------------------------

# Connect to drone and take off
vehicle = drone_control.connect_vehicle('udp:127.0.0.1:14550')
drone_control.arm_and_takeoff(vehicle, 15)  # 15 m altitude
cooldown = 0                                # frames until next move allowed

# Load YOLO model
model = YOLO("yolov8n.pt")

# Open video
cap = cv2.VideoCapture(VIDEO_PATH)
if not cap.isOpened():
    print("Error: could not open video", VIDEO_PATH)
    drone_control.land_and_close(vehicle)
    raise SystemExit(1)

prev_centers = {}   # id -> (x, y)
next_id = 0


def estimate_distance_from_box(h_pixels: float):
    if h_pixels <= 0:
        return None
    return (FOCAL_PIXELS * KNOWN_HEIGHT_M) / h_pixels

frame_counter = 0

while True:
    ok, frame = cap.read()
    if not ok:
        break
        
    results = model(frame, imgsz=640, verbose=False)[0]
    current_objects = []   # (id, cx, cy, label, distance_m, (x1,y1,x2,y2))

    # ---- detection + simple tracking + distance ----
    for box in results.boxes:
        x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
        cls_id = int(box.cls[0].item())
        label = results.names[cls_id]

        cx = 0.5 * (x1 + x2)
        cy = 0.5 * (y1 + y2)

        assigned_id = None
        min_dist = 1e9
        for oid, (px, py) in prev_centers.items():
            d = math.hypot(cx - px, cy - py)
            if d < min_dist and d < 50:   # 50 px max link distance
                min_dist = d
                assigned_id = oid

        if assigned_id is None:
            assigned_id = next_id
            next_id += 1

        h_box = y2 - y1
        distance_m = estimate_distance_from_box(h_box)

        current_objects.append(
            (assigned_id, cx, cy, label, distance_m, (x1, y1, x2, y2))
        )

    # ---- motion + SAFE / TOO_CLOSE ----
    nearest_violation = None   # (distance_m, required_sep, label, moving)

    for oid, cx, cy, label, distance_m, (x1, y1, x2, y2) in current_objects:
        moving = False
        if oid in prev_centers:
            px, py = prev_centers[oid]
            delta = math.hypot(cx - px, cy - py)
            moving = delta > MOTION_THRESH

        sep = SAFE_MOVING_M if moving else SAFE_STATIC_M

        status = "SAFE"
        if distance_m is not None and distance_m < sep:
            status = "TOO_CLOSE"
            if (nearest_violation is None) or (distance_m < nearest_violation[0]):
                nearest_violation = (distance_m, sep, label, moving)

        color = (0, 255, 0) if status == "SAFE" else (0, 0, 255)
        cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)

        if distance_m is not None:
            txt = f"{label} {distance_m:.1f}m"
        else:
            txt = f"{label} ?m"
        txt += " MOV" if moving else " STILL"
        txt += " " + status

        cv2.putText(
            frame,
            txt,
            (int(x1), int(max(0, y1 - 5))),
            cv2.FONT_HERSHEY_SIMPLEX,
            2.8,
            color,
            3,
        )

    # nearest violation summary
    if nearest_violation:
        d, sep, lbl, mov = nearest_violation
        msg = f"NEAREST VIOLATION: {lbl} {d:.1f}m (needs {sep:.1f}m) " \
              f"{'MOVING' if mov else 'STATIC'}"
        cv2.putText(
            frame,
            msg,
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            2.9,
            (0, 0, 255),
            3,
        )

    # ---- drone avoidance using DroneKit ----
    if cooldown > 0:
        cooldown -= 1

    if nearest_violation and cooldown == 0:
        d, sep, lbl, mov = nearest_violation
        print(f"[AVOID] Too close to {lbl} at {d:.1f} m (needs {sep:.1f} m); "
              f"moving back {BACKOFF_METERS} m")
        drone_control.goto_relative(vehicle, -BACKOFF_METERS, 0.0)
        cooldown = COOLDOWN_FRAMES

    # ---- display ----
    frame_counter +=1
    
    if frame_counter % FRAME_SKIP != 0:
        display_frame = cv2.resize(frame, (DISPLAY_W, DISPLAY_H), interpolation=cv2.INTER_AREA)
        cv2.imshow("vision_demo", display_frame)
        key = cv2.waitKey(1) & 0xFF
        if key == 27 or key == ord('q'):
            break
        continue

    prev_centers = {
        oid: (cx, cy)
        for oid, cx, cy, _lbl, _dist, _b in current_objects
    }

# cleanup
cap.release()
cv2.destroyAllWindows()
drone_control.land_and_close(vehicle)

