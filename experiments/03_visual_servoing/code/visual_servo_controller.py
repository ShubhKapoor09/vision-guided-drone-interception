#!/usr/bin/env python3
"""
======================================================================
 VISUAL SERVOING : VISUAL SERVOING  (drone follows what it sees)
======================================================================
WHAT THIS DOES
  A single drone uses its onboard camera to detect a coloured object,
  finds that object's position in the image, and flies so as to keep
  the object centred in view. The drone is no longer following a
  mathematical path; it is reacting to the world through vision.

THE CONTROL IDEA (image-based visual servoing)
  1. Detect the target -> get its pixel position (cx, cy).
  2. Compute pixel error from image centre:
         err_x = cx - width/2      (target left/right of centre)
         err_y = cy - height/2     (target up/down in frame)
  3. Convert pixel error into a velocity command:
         - err_x  -> East/West velocity  (yaw the drone toward it,
                     or strafe; here we strafe in body-forward frame)
         - err_y  -> forward/back or altitude, depending on camera
                     mounting. For a FORWARD-facing camera, err_y maps
                     to altitude; for a DOWN-facing camera it maps to
                     forward/back.
  This script assumes a FORWARD-facing camera and maps:
         err_x -> yaw rate  (turn to face the target)
         object size -> forward velocity (approach until big enough)
         err_y -> altitude adjust (keep it vertically centred)

WHY MAP SIZE TO FORWARD SPEED
  A single camera cannot measure distance directly. But a known
  object looks bigger as you get closer. So we use the detected
  blob's area as a proxy for range: small blob = far = go forward;
  target area reached = stop. This is a standard monocular trick.

TUNING NOTES (you WILL adjust these live)
  HSV_LOWER / HSV_UPPER : the colour range of your target object.
                          Print the HSV under your object and set a
                          band around it. This is the #1 thing to
                          tune. Too tight = target flickers/lost.
                          Too loose = it locks onto the background.
  K_YAW      : how hard it turns toward the target. Oscillating
               left/right -> lower it.
  K_ALT      : vertical centring gain.
  TARGET_AREA: the blob area (px) at which the drone stops
               approaching. Bigger = drone gets closer.
  K_FWD      : approach speed gain.

FRAME SOURCE
  get_frame() below is written to be swapped: it tries the Gazebo
  topic first (Path B) and falls back to cv2.VideoCapture, exactly
  like visual_servoa_camera_test.py. Develop against whichever works.
======================================================================
"""

import asyncio
import time
import numpy as np
import cv2
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityBodyYawspeed

DRONE_ADDR = "udpin://0.0.0.0:14540"
CONTROL_HZ = 20.0
DT = 1.0 / CONTROL_HZ

# ----- colour detection (TUNE THESE for your object) -----
# default: a bright red object (red wraps in HSV so we use two bands)
HSV_LOWER1 = np.array([0, 120, 70]);    HSV_UPPER1 = np.array([10, 255, 255])
HSV_LOWER2 = np.array([170, 120, 70]);  HSV_UPPER2 = np.array([180, 255, 255])
MIN_BLOB_AREA = 300      # ignore specks smaller than this (px)

# ----- servoing gains (TUNE) -----
K_YAW = 60.0             # deg/s per normalised x-error
K_ALT = 1.5             # m/s per normalised y-error
K_FWD = 2.0             # m/s approach gain
TARGET_AREA = 15000      # stop approaching when blob this big (px)
MAX_FWD = 2.0
MAX_YAWRATE = 45.0       # deg/s


# ======================================================================
#  Frame source (Path B first, fallback second) -- same as camera test
# ======================================================================
class FrameSource:
    def __init__(self, topic=None, fallback=0):
        self.mode = None
        self.latest = None
        self._cap = None
        if topic:
            self.mode = self._try_gz(topic)
        if not self.mode:
            self._cap = cv2.VideoCapture(fallback)
            self.mode = "cv" if self._cap.isOpened() else None

    def _try_gz(self, topic):
        try:
            from gz.transport13 import Node
            from gz.msgs10.image_pb2 import Image
        except ImportError:
            return None

        def cb(msg):
            data = np.frombuffer(msg.data, dtype=np.uint8)
            try:
                img = data.reshape((msg.height, msg.width, 3))
                self.latest = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            except ValueError:
                self.latest = None
        self._node = Node()
        return "gz" if self._node.subscribe(Image, topic, cb) else None

    def get(self):
        if self.mode == "gz":
            return self.latest
        if self.mode == "cv":
            ok, f = self._cap.read()
            return f if ok else None
        return None


# ======================================================================
#  Vision: find the coloured target, return (cx, cy, area) or None
# ======================================================================
def detect_target(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LOWER1, HSV_UPPER1) | \
           cv2.inRange(hsv, HSV_LOWER2, HSV_UPPER2)
    mask = cv2.erode(mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                               cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    area = cv2.contourArea(c)
    if area < MIN_BLOB_AREA:
        return None
    M = cv2.moments(c)
    cx = int(M["m10"] / M["m00"])
    cy = int(M["m01"] / M["m00"])
    return cx, cy, area


# ======================================================================
#  Connection / offboard helpers
# ======================================================================
async def connect(addr):
    d = System()
    await d.connect(system_address=addr)
    async for s in d.core.connection_state():
        if s.is_connected:
            break
    async for h in d.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            break
    return d


async def arm_takeoff_offboard(d):
    await d.action.arm()
    await d.action.set_takeoff_altitude(3.0)
    await d.action.takeoff()
    await asyncio.sleep(8)
    # body-frame command: (forward, right, down, yaw_rate)
    await d.offboard.set_velocity_body(VelocityBodyYawspeed(0, 0, 0, 0))
    await d.offboard.start()


# ======================================================================
#  MAIN visual servoing loop
# ======================================================================
async def main():
    # to use the Gazebo camera, pass the topic string here:
    #   src = FrameSource(topic="/world/default/model/.../image")
    src = FrameSource(topic=None)   # None -> webcam/video fallback while testing
    if src.mode is None:
        print("no frame source. Fix the camera bridge (visual_servoa) first.")
        return

    drone = await connect(DRONE_ADDR)
    await arm_takeoff_offboard(drone)
    print("visual servoing active. Press q to stop.")

    while True:
        frame = src.get()
        if frame is None:
            await asyncio.sleep(DT)
            continue
        h, w = frame.shape[:2]
        found = detect_target(frame)

        if found:
            cx, cy, area = found
            # normalised errors in [-1, 1]
            err_x = (cx - w / 2) / (w / 2)
            err_y = (cy - h / 2) / (h / 2)

            yaw_rate = float(np.clip(K_YAW * err_x, -MAX_YAWRATE, MAX_YAWRATE))
            # approach until the blob is big enough (i.e. close enough)
            fwd = float(np.clip(K_FWD * (1 - area / TARGET_AREA), 0, MAX_FWD))
            down = float(K_ALT * err_y)   # blob below centre -> descend

            await drone.offboard.set_velocity_body(
                VelocityBodyYawspeed(fwd, 0.0, down, yaw_rate))

            # draw for the demo video
            cv2.circle(frame, (cx, cy), 8, (0, 255, 0), -1)
            cv2.putText(frame, f"area={int(area)} fwd={fwd:.2f} yaw={yaw_rate:.0f}",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        else:
            # target not seen: stop and slowly spin to search
            await drone.offboard.set_velocity_body(
                VelocityBodyYawspeed(0, 0, 0, 20.0))
            cv2.putText(frame, "searching...", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

        cv2.imshow("Visual servoing", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
        await asyncio.sleep(DT)

    try:
        await drone.offboard.stop()
    except OffboardError:
        pass
    await drone.action.land()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    asyncio.run(main())
