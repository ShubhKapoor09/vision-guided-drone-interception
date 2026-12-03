#!/usr/bin/env python3
"""
======================================================================
 LAYER 3 : VISION-BASED PURSUIT  (fusion of Layers 1 and 2)
======================================================================
WHAT THIS DOES
  Combines Layer 1 and Layer 2. Instead of the pursuer reading the
  target's exact position from telemetry, the pursuer now SEES the
  target through its camera and intercepts based only on what the
  camera detects -- the honest, realistic form of interception.

  Target  : plain X500, flies the figure-eight, carries a red marker.
  Pursuer : x500_mono_cam, detects the red marker, steers yaw from
            pixel x-error, closes range via forward velocity, and
            declares a visual intercept when the blob area is large
            enough.

WHY VISUAL PURSUIT STEERING, NOT FULL PN
  Estimating line-of-sight RATE from vision alone is noisy, so this
  layer uses pursuit steering (turn toward the seen bearing, drive
  forward to close) rather than full Proportional Navigation. This
  is the deliberate, honest tradeoff documented in the report.

======================================================================
 CHANGES FROM THE ORIGINAL DRAFT (all outside the pursuit logic)
======================================================================
  1. PORTS corrected to the verified manual PX4 setup:
        TARGET  Onboard destination -> 14541
        PURSUER Onboard destination -> 14542
     (Layer 1 confirmed these via `mavlink status`.)

  2. DISTINCT MAVSDK server ports (50051 / 50052) so the two
     System() objects do not collide on the same default gRPC
     server -- the exact bug that silently duplicated telemetry in
     Layer 1. Same fix applied here pre-emptively.

  3. CAMERA TOPIC is now set from CAMERA_TOPIC below instead of
     topic=None, so the pursuer actually uses the Gazebo camera.
     >>> SET THIS to the pursuer camera topic you find with:
         gz topic -l | grep image
     The default below matches the Layer 2 mono-cam topic pattern;
     change the model name if your pursuer instance is named
     differently.

  4. MARKER-VISIBILITY SAFEGUARDS (the one genuinely new Layer-3
     risk -- a marker on a same-altitude moving drone can leave the
     forward camera's view, or the detector can grab a one-frame
     speck). Two small, clearly-marked robustness additions that do
     NOT change the guidance law:
       (a) DETECT_MIN_FRAMES: require the target to be seen for a
           few consecutive frames before acting, to reject flicker.
       (b) LOST_HOLD_FRAMES: when detection drops for only a short
           time, keep the last yaw direction briefly instead of
           immediately spinning to search -- this keeps a
           momentarily-occluded target from throwing the pursuer
           into a full search spin.
     Both can be set to 1 / 0 to recover the original behaviour
     exactly.

  The pursuit math (pixel-x -> yaw, area -> forward, area threshold
  -> intercept) is UNCHANGED.
======================================================================
"""

import asyncio
import numpy as np
import cv2
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityBodyYawspeed

# ----------------------------------------------------------------------
# CHANGE 1: verified ports (target 14541, pursuer 14542)
# ----------------------------------------------------------------------
TARGET_ADDR = "udpin://0.0.0.0:14541"
PURSUER_ADDR = "udpin://0.0.0.0:14542"

# ----------------------------------------------------------------------
# CHANGE 2: distinct MAVSDK gRPC server ports (unrelated to the MAVLink
# ports above) so the two System() objects never collide.
# ----------------------------------------------------------------------
TARGET_MAVSDK_PORT = 50051
PURSUER_MAVSDK_PORT = 50052

# ----------------------------------------------------------------------
# CHANGE 3: the pursuer's camera topic. SET THIS to the value from
#   gz topic -l | grep image
# The pattern below matches Layer 2's mono-cam; adjust the model name
# if your pursuer instance is named differently.
# ----------------------------------------------------------------------
CAMERA_TOPIC = "/world/default/model/x500_mono_cam_0/link/camera_link/sensor/camera/image"

CONTROL_HZ = 20.0
DT = 1.0 / CONTROL_HZ

# ---- red detection (two HSV bands, because red wraps around 0/180) ----
HSV_LOWER1 = np.array([0, 120, 70]);    HSV_UPPER1 = np.array([10, 255, 255])
HSV_LOWER2 = np.array([170, 120, 70]);  HSV_UPPER2 = np.array([180, 255, 255])
MIN_BLOB_AREA = 300

# ---- guidance gains (UNCHANGED) ----
K_YAW = 70.0
K_FWD = 2.5
MAX_FWD = 3.0
MAX_YAWRATE = 60.0
INTERCEPT_AREA = 40000     # blob this big => close enough => intercept

# ----------------------------------------------------------------------
# CHANGE 4: marker-visibility safeguards. Set DETECT_MIN_FRAMES=1 and
# LOST_HOLD_FRAMES=0 to recover the exact original behaviour.
# ----------------------------------------------------------------------
DETECT_MIN_FRAMES = 3      # consecutive detections required before acting
LOST_HOLD_FRAMES = 10      # frames to hold last yaw when detection drops
                           # (10 frames @ 20 Hz = 0.5 s) before searching
SEARCH_YAWRATE = 30.0      # deg/s spin when genuinely lost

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
        # Try Gazebo Harmonic bindings first, then Garden, matching the
        # Layer 2 camera bridge that is already proven on this machine.
        try:
            from gz.transport13 import Node
            from gz.msgs10.image_pb2 import Image
        except ImportError:
            try:
                from gz.transport12 import Node
                from gz.msgs9.image_pb2 import Image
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
    if M["m00"] == 0:
        return None
    return int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"]), area


async def connect(addr, mavsdk_port, label):
    # distinct mavsdk_port per vehicle -> no server collision
    d = System(port=mavsdk_port)
    print(f"[{label}] connecting on {addr} (mavsdk port {mavsdk_port}) ...")
    await d.connect(system_address=addr)
    async for s in d.core.connection_state():
        if s.is_connected:
            print(f"[{label}] connected")
            break
    async for h in d.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            print(f"[{label}] position estimate OK")
            break
    return d


async def arm_takeoff(d, label, body=False):
    await d.action.arm()
    await d.action.set_takeoff_altitude(3.0)
    await d.action.takeoff()
    print(f"[{label}] taking off to 3.0 m")
    await asyncio.sleep(8)
    if body:
        await d.offboard.set_velocity_body(VelocityBodyYawspeed(0, 0, 0, 0))
    else:
        from mavsdk.offboard import VelocityNedYaw
        await d.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
    await d.offboard.start()
    print(f"[{label}] offboard started")


async def fly_target_fig8(d):
    import math, time
    from mavsdk.offboard import VelocityNedYaw
    async for pv in d.telemetry.position_velocity_ned():
        break  # just wait for first telemetry so offboard is live
    t0 = time.monotonic()
    while True:
        t = time.monotonic() - t0
        ff_n = A * OMEGA * math.cos(OMEGA * t)
        ff_e = 2 * B * OMEGA * math.cos(2 * OMEGA * t)
        await d.offboard.set_velocity_ned(VelocityNedYaw(ff_n, ff_e, 0.0, 0.0))
        await asyncio.sleep(DT)


async def main():
    target = await connect(TARGET_ADDR, TARGET_MAVSDK_PORT, "TARGET")
    pursuer = await connect(PURSUER_ADDR, PURSUER_MAVSDK_PORT, "PURSUER")

    await arm_takeoff(target, "TARGET", body=False)
    await arm_takeoff(pursuer, "PURSUER", body=True)

    asyncio.ensure_future(fly_target_fig8(target))
    await asyncio.sleep(3)  # head start so there is something to chase

    # CHANGE 3: actually use the confirmed camera topic
    src = FrameSource(topic=CAMERA_TOPIC)
    if src.mode is None:
        print("no frame source; fix the camera bridge first.")
        return
    print(f"[CAMERA] frame source mode = {src.mode}")

    print("visual pursuit active. Press q to stop.")

    # CHANGE 4 state: detection debounce + brief lost-hold
    consec_detections = 0
    lost_counter = 0
    last_yaw_rate = 0.0
    intercepted = False

    while True:
        frame = src.get()
        if frame is None:
            await asyncio.sleep(DT)
            continue
        h, w = frame.shape[:2]
        found = detect_target(frame)

        if found:
            cx, cy, area = found
            consec_detections += 1
            lost_counter = 0

            # require a few consecutive detections before acting (anti-flicker)
            if consec_detections >= DETECT_MIN_FRAMES:
                err_x = (cx - w / 2) / (w / 2)
                yaw_rate = float(np.clip(K_YAW * err_x, -MAX_YAWRATE, MAX_YAWRATE))
                fwd = float(np.clip(K_FWD * (1 - area / INTERCEPT_AREA), 0, MAX_FWD))
                last_yaw_rate = yaw_rate

                await pursuer.offboard.set_velocity_body(
                    VelocityBodyYawspeed(fwd, 0, 0, yaw_rate))

                cv2.circle(frame, (cx, cy), 8, (0, 255, 0), -1)
                cv2.putText(frame, f"area={int(area)} err_x={err_x:+.3f} "
                            f"fwd={fwd:.2f} yaw={yaw_rate:+.0f}", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

                if area > INTERCEPT_AREA:
                    print(f"\n*** VISUAL INTERCEPT (area={int(area)}) ***")
                    intercepted = True
                    break
            else:
                # seen, but not yet confirmed -> hold still briefly
                await pursuer.offboard.set_velocity_body(
                    VelocityBodyYawspeed(0, 0, 0, 0))
                cv2.putText(frame, f"acquiring ({consec_detections}/{DETECT_MIN_FRAMES})",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
        else:
            consec_detections = 0
            lost_counter += 1
            if lost_counter <= LOST_HOLD_FRAMES:
                # brief occlusion: keep last yaw direction, no forward
                await pursuer.offboard.set_velocity_body(
                    VelocityBodyYawspeed(0, 0, 0, last_yaw_rate))
                cv2.putText(frame, f"target lost, holding ({lost_counter})", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2)
            else:
                # genuinely lost: slow search spin
                await pursuer.offboard.set_velocity_body(
                    VelocityBodyYawspeed(0, 0, 0, SEARCH_YAWRATE))
                cv2.putText(frame, "searching...", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)

        cv2.imshow("Visual pursuit", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
        await asyncio.sleep(DT)

    # clean shutdown
    for d, lbl in ((pursuer, "PURSUER"), (target, "TARGET")):
        try:
            await d.offboard.stop()
        except OffboardError:
            pass
        await d.action.land()
    cv2.destroyAllWindows()
    print("both drones landing;", "visual intercept achieved" if intercepted else "no intercept")


if __name__ == "__main__":
    asyncio.run(main())
