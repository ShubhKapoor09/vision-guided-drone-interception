#!/usr/bin/env python3
"""
======================================================================
 LAYER 3 : VISION-BASED PURSUIT  (fusion, only if time allows)
======================================================================
WHAT THIS DOES
  Combines Layer 1 and Layer 2. Instead of the pursuer reading the
  target's exact position from telemetry (which is "cheating"), the
  pursuer now SEES the target through its camera and intercepts based
  only on what the camera detects. This is the honest, realistic
  version of interception: a real interceptor does not get a data
  link from its target.

WHY THIS IS THE IMPRESSIVE FINALE
  Layer 1 proves you understand guidance (PN).
  Layer 2 proves you understand perception (vision -> control).
  Layer 3 proves you can fuse them: perception-driven guidance,
  which is exactly what real autonomous interceptor / follower
  drones do.

HOW IT WORKS
  - Drone 1 (target) flies the figure-eight, and carries a coloured
    marker so it is visually distinct.
  - Drone 2 (pursuer) runs the camera. It detects the target blob,
    and uses the blob's horizontal position to steer (like Layer 2)
    while driving forward to close range (like Layer 1's approach).
  - The blob getting larger => target getting closer => intercept
    when the blob exceeds an area threshold.

  We deliberately keep the guidance simple here (pursuit steering on
  the visual bearing) rather than full PN, because estimating LOS
  RATE from vision alone is noisy. The report should note this as the
  honest engineering tradeoff: full PN needs a clean LOS-rate
  estimate, which vision-only makes noisy, so Layer 3 uses visual
  pursuit steering. Getting LOS rate reliably from vision is itself a
  future extension.

TUNING NOTES
  Same HSV and gain notes as Layer 2. Additionally:
  INTERCEPT_AREA : blob area at which intercept is declared.
  This script reuses the camera bridge pattern from Layer 2.
======================================================================
"""

import asyncio
import numpy as np
import cv2
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityBodyYawspeed

# reuse detection + frame source from Layer 2 by importing if available,
# else the same definitions are inlined here for a standalone file.
PURSUER_ADDR = "udpin://0.0.0.0:14541"
TARGET_ADDR = "udpin://0.0.0.0:14540"
CONTROL_HZ = 20.0
DT = 1.0 / CONTROL_HZ

HSV_LOWER1 = np.array([0, 120, 70]);    HSV_UPPER1 = np.array([10, 255, 255])
HSV_LOWER2 = np.array([170, 120, 70]);  HSV_UPPER2 = np.array([180, 255, 255])
MIN_BLOB_AREA = 300
K_YAW = 70.0
K_FWD = 2.5
MAX_FWD = 3.0
MAX_YAWRATE = 60.0
INTERCEPT_AREA = 40000     # blob this big => close enough => intercept

# ---- figure-eight params for the target ----
A, B, OMEGA = 3.0, 1.5, 0.45


class FrameSource:
    def __init__(self, topic=None, fallback=0):
        self.mode, self.latest, self._cap = None, None, None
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


def detect_target(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LOWER1, HSV_UPPER1) | \
           cv2.inRange(hsv, HSV_LOWER2, HSV_UPPER2)
    mask = cv2.erode(mask, None, 2); mask = cv2.dilate(mask, None, 2)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    area = cv2.contourArea(c)
    if area < MIN_BLOB_AREA:
        return None
    M = cv2.moments(c)
    return int(M["m10"]/M["m00"]), int(M["m01"]/M["m00"]), area


async def connect(addr):
    d = System(); await d.connect(system_address=addr)
    async for s in d.core.connection_state():
        if s.is_connected: break
    async for h in d.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok: break
    return d


async def arm_takeoff(d, body=False):
    await d.action.arm(); await d.action.set_takeoff_altitude(3.0)
    await d.action.takeoff(); await asyncio.sleep(8)
    if body:
        await d.offboard.set_velocity_body(VelocityBodyYawspeed(0,0,0,0))
    else:
        from mavsdk.offboard import VelocityNedYaw
        await d.offboard.set_velocity_ned(VelocityNedYaw(0,0,0,0))
    await d.offboard.start()


async def fly_target_fig8(d):
    import math, time
    from mavsdk.offboard import VelocityNedYaw
    async for pv in d.telemetry.position_velocity_ned():
        home_n, home_e, hold_d = pv.position.north_m, pv.position.east_m, pv.position.down_m
        break
    t0 = time.monotonic()
    while True:
        t = time.monotonic() - t0
        ff_n = A*OMEGA*math.cos(OMEGA*t)
        ff_e = 2*B*OMEGA*math.cos(2*OMEGA*t)
        await d.offboard.set_velocity_ned(VelocityNedYaw(ff_n, ff_e, 0.0, 0.0))
        await asyncio.sleep(DT)


async def main():
    target = await connect(TARGET_ADDR)
    pursuer = await connect(PURSUER_ADDR)
    await arm_takeoff(target, body=False)
    await arm_takeoff(pursuer, body=True)

    asyncio.ensure_future(fly_target_fig8(target))
    await asyncio.sleep(3)

    # to use the Gazebo camera, pass the pursuer camera topic here
    src = FrameSource(topic=None)
    if src.mode is None:
        print("no frame source; fix camera bridge first."); return

    print("visual pursuit active. Press q to stop.")
    while True:
        frame = src.get()
        if frame is None:
            await asyncio.sleep(DT); continue
        h, w = frame.shape[:2]
        found = detect_target(frame)
        if found:
            cx, cy, area = found
            err_x = (cx - w/2) / (w/2)
            yaw_rate = float(np.clip(K_YAW*err_x, -MAX_YAWRATE, MAX_YAWRATE))
            fwd = float(np.clip(K_FWD*(1 - area/INTERCEPT_AREA), 0, MAX_FWD))
            await pursuer.offboard.set_velocity_body(
                VelocityBodyYawspeed(fwd, 0, 0, yaw_rate))
            cv2.circle(frame, (cx, cy), 8, (0,255,0), -1)
            cv2.putText(frame, f"area={int(area)}", (10,30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)
            if area > INTERCEPT_AREA:
                print("\n*** VISUAL INTERCEPT ***")
                break
        else:
            await pursuer.offboard.set_velocity_body(
                VelocityBodyYawspeed(0,0,0,30.0))
            cv2.putText(frame, "searching...", (10,30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,0,255), 2)
        cv2.imshow("Visual pursuit", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
        await asyncio.sleep(DT)

    for d in (pursuer, target):
        try: await d.offboard.stop()
        except OffboardError: pass
        await d.action.land()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    asyncio.run(main())
