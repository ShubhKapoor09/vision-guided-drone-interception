#!/usr/bin/env python3
"""
Vision-guided pursuit controller.

A camera-equipped quadrotor detects a red visual marker carried by a second
quadrotor, and guides itself to intercept using only camera imagery. No target
telemetry is used anywhere in the guidance path.

Guidance law
------------
Horizontal image error steers the aircraft:

    err_x    = (cx - width/2) / (width/2)
    yaw_rate = clip(K_YAW * err_x, -MAX_YAWRATE, +MAX_YAWRATE)

A monocular camera cannot measure range, so the detected blob area is used as
an inverse range proxy: a known object subtends more pixels as the observer
closes. Forward speed therefore decays to zero as the target fills the frame,
and the same quantity provides the intercept criterion:

    fwd = clip(K_FWD * (1 - area/INTERCEPT_AREA), 0, MAX_FWD)
    intercept when area > INTERCEPT_AREA

Pursuit steering is used rather than full Proportional Navigation. PN requires
a clean line-of-sight rate; differentiating a vision-derived bearing produces
an estimate too noisy to use without filtering.

Startup sequence
----------------
PX4 rejects an arm request from a vehicle latched in Offboard mode with no
setpoint stream. The required order is therefore:

    stream setpoints -> offboard.start() -> arm() -> climb on velocity

takeoff() is not used: both vehicles are velocity-controlled throughout, and
mixing Takeoff mode with a later forced Offboard switch causes mode conflict.
"""

import asyncio
import csv
import math
import time

import numpy as np
import cv2
from mavsdk import System
from mavsdk.offboard import (
    OffboardError,
    VelocityBodyYawspeed,
    VelocityNedYaw,
)

# MAVLink endpoints (Onboard channel destination port of each PX4 instance)
TARGET_ADDR = "udpin://0.0.0.0:14540"
PURSUER_ADDR = "udpin://0.0.0.0:14541"

# Each System() spawns its own mavsdk_server; distinct ports keep the two
# vehicles' telemetry streams separate.
TARGET_MAVSDK_PORT = 50051
PURSUER_MAVSDK_PORT = 50052

CAMERA_TOPIC = (
    "/world/default/model/x500_mono_cam_1/link/camera_link/sensor/camera/image"
)

CONTROL_HZ = 20.0
DT = 1.0 / CONTROL_HZ

# Flight profile
FLIGHT_ALT = 3.0            # m
CLIMB_SPEED = 1.0           # m/s
CLIMB_TIME = 6.0            # s
HEAD_START = 3.0            # s of target motion before pursuit begins
SETPOINT_PRIME_TIME = 1.0   # s of setpoint streaming before offboard.start()
MISSION_TIMEOUT = 120.0     # s

# Red detection. Red wraps around the HSV hue boundary, so two bands are needed.
HSV_LOWER1 = np.array([0, 120, 70]);   HSV_UPPER1 = np.array([10, 255, 255])
HSV_LOWER2 = np.array([170, 120, 70]); HSV_UPPER2 = np.array([180, 255, 255])
MIN_BLOB_AREA = 300

# Guidance gains
K_YAW = 70.0
K_FWD = 2.5
MAX_FWD = 3.0
MAX_YAWRATE = 60.0
INTERCEPT_AREA = 40000

# Detection robustness. A moving target at matched altitude leaves the camera
# frame frequently, so raw detections cannot be acted on directly.
DETECT_MIN_FRAMES = 3      # consecutive detections before acting
LOST_HOLD_FRAMES = 10      # hold last yaw for 0.5 s before declaring lost
SEARCH_YAWRATE = 30.0      # deg/s scan when genuinely lost

# Target figure-eight (Lissajous)
A, B, OMEGA = 3.0, 1.5, 0.45

LOG_FILE = "layer3_log.csv"


class FrameSource:
    """Camera frames from Gazebo Transport, with a webcam fallback for
    offline development."""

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
    """Return (cx, cy, area) of the largest red region, or None."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LOWER1, HSV_UPPER1) | \
           cv2.inRange(hsv, HSV_LOWER2, HSV_UPPER2)
    mask = cv2.erode(mask, None, 2)
    mask = cv2.dilate(mask, None, 2)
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


async def start_offboard_and_arm(d, label, body_frame):
    """Prime the setpoint stream, enter Offboard, arm, then climb."""
    zero_sp = (VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0) if body_frame
               else VelocityNedYaw(0.0, 0.0, 0.0, 0.0))
    send = (d.offboard.set_velocity_body if body_frame
            else d.offboard.set_velocity_ned)

    print(f"[{label}] priming setpoint stream ...")
    t_end = time.monotonic() + SETPOINT_PRIME_TIME
    while time.monotonic() < t_end:
        await send(zero_sp)
        await asyncio.sleep(DT)

    try:
        await d.offboard.start()
        print(f"[{label}] offboard started")
    except OffboardError as e:
        print(f"[{label}] offboard start failed: {e._result.result}")
        raise

    await d.action.arm()
    print(f"[{label}] armed")

    print(f"[{label}] climbing to ~{FLIGHT_ALT} m ...")
    climb_sp = (VelocityBodyYawspeed(0.0, 0.0, -CLIMB_SPEED, 0.0) if body_frame
                else VelocityNedYaw(0.0, 0.0, -CLIMB_SPEED, 0.0))
    t_end = time.monotonic() + CLIMB_TIME
    while time.monotonic() < t_end:
        await send(climb_sp)
        await asyncio.sleep(DT)

    t_end = time.monotonic() + 1.0
    while time.monotonic() < t_end:
        await send(zero_sp)
        await asyncio.sleep(DT)
    print(f"[{label}] at altitude, holding")


async def fly_target_fig8(d):
    """Target figure-eight, run as a background task."""
    t0 = time.monotonic()
    while True:
        t = time.monotonic() - t0
        ff_n = A * OMEGA * math.cos(OMEGA * t)
        ff_e = 2 * B * OMEGA * math.cos(2 * OMEGA * t)
        await d.offboard.set_velocity_ned(VelocityNedYaw(ff_n, ff_e, 0.0, 0.0))
        await asyncio.sleep(DT)


async def main():
    print("=" * 60)
    print(" VISION-GUIDED PURSUIT")
    print("=" * 60)

    # Verify the camera before committing to a flight.
    print(f"[CAMERA] opening {CAMERA_TOPIC}")
    src = FrameSource(topic=CAMERA_TOPIC)
    if src.mode is None:
        print("[CAMERA] no frame source. Fix the camera bridge first.")
        return
    print(f"[CAMERA] frame source mode = {src.mode}")
    if src.mode != "gz":
        print("[CAMERA] fell back to webcam; aborting, Gazebo camera required.")
        return

    for _ in range(100):
        if src.get() is not None:
            break
        await asyncio.sleep(0.05)
    if src.get() is None:
        print("[CAMERA] subscribed but no frames arriving. Check the topic name.")
        return
    print("[CAMERA] receiving frames")

    target = await connect(TARGET_ADDR, TARGET_MAVSDK_PORT, "TARGET")
    pursuer = await connect(PURSUER_ADDR, PURSUER_MAVSDK_PORT, "PURSUER")

    log_file = open(LOG_FILE, "w", newline="")
    logger = csv.writer(log_file)
    logger.writerow([
        "t", "cx", "cy", "area", "err_x", "err_y",
        "yaw_rate", "fwd", "down", "detected", "state", "intercept",
    ])

    target_task = None
    intercepted = False

    try:
        await start_offboard_and_arm(target, "TARGET", body_frame=False)
        await start_offboard_and_arm(pursuer, "PURSUER", body_frame=True)

        target_task = asyncio.ensure_future(fly_target_fig8(target))
        print(f"[TARGET] figure-eight running, {HEAD_START}s head start")
        await asyncio.sleep(HEAD_START)

        print("\nvisual pursuit active. Press q in the window to stop.\n")

        consec_detections = 0
        lost_counter = 0
        last_yaw_rate = 0.0
        t0 = time.time()
        next_print = 0.0

        while True:
            t = time.time() - t0
            if t > MISSION_TIMEOUT:
                print(f"\n[timeout] no intercept within {MISSION_TIMEOUT}s")
                break

            frame = src.get()
            if frame is None:
                await asyncio.sleep(DT)
                continue

            h, w = frame.shape[:2]
            found = detect_target(frame)

            cx = cy = area = err_x = err_y = ""
            yaw_rate = fwd = down = 0.0
            detected = 0
            state = ""

            if found:
                cx, cy, area = found
                detected = 1
                consec_detections += 1
                lost_counter = 0

                if consec_detections >= DETECT_MIN_FRAMES:
                    state = "TRACK"
                    err_x = (cx - w / 2) / (w / 2)
                    err_y = (cy - h / 2) / (h / 2)
                    yaw_rate = float(np.clip(K_YAW * err_x,
                                             -MAX_YAWRATE, MAX_YAWRATE))
                    fwd = float(np.clip(K_FWD * (1 - area / INTERCEPT_AREA),
                                        0, MAX_FWD))
                    last_yaw_rate = yaw_rate

                    await pursuer.offboard.set_velocity_body(
                        VelocityBodyYawspeed(fwd, 0.0, down, yaw_rate))

                    cv2.circle(frame, (cx, cy), 8, (0, 255, 0), -1)
                    cv2.putText(frame,
                                f"area={int(area)} err_x={err_x:+.3f} "
                                f"fwd={fwd:.2f} yaw={yaw_rate:+.0f}",
                                (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                                0.55, (0, 255, 0), 2)

                    if area > INTERCEPT_AREA:
                        logger.writerow([
                            f"{t:.3f}", cx, cy, f"{area:.1f}",
                            f"{err_x:.6f}", f"{err_y:.6f}",
                            f"{yaw_rate:.3f}", f"{fwd:.3f}", f"{down:.3f}",
                            1, "INTERCEPT", 1,
                        ])
                        log_file.flush()
                        print(f"\n*** VISUAL INTERCEPT at t={t:.2f}s "
                              f"(area={int(area)}) ***")
                        intercepted = True
                        break
                else:
                    state = "ACQUIRING"
                    await pursuer.offboard.set_velocity_body(
                        VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
                    cv2.putText(frame,
                                f"acquiring ({consec_detections}/"
                                f"{DETECT_MIN_FRAMES})",
                                (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                                0.55, (0, 200, 255), 2)
            else:
                consec_detections = 0
                lost_counter += 1
                if lost_counter <= LOST_HOLD_FRAMES:
                    state = "HOLD"
                    yaw_rate = last_yaw_rate
                    cv2.putText(frame,
                                f"target lost, holding ({lost_counter})",
                                (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                                0.55, (0, 165, 255), 2)
                else:
                    state = "SEARCH"
                    yaw_rate = SEARCH_YAWRATE
                    cv2.putText(frame, "searching...", (10, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
                await pursuer.offboard.set_velocity_body(
                    VelocityBodyYawspeed(0.0, 0.0, 0.0, yaw_rate))

            logger.writerow([
                f"{t:.3f}", cx, cy,
                f"{area:.1f}" if area != "" else "",
                f"{err_x:.6f}" if err_x != "" else "",
                f"{err_y:.6f}" if err_y != "" else "",
                f"{yaw_rate:.3f}", f"{fwd:.3f}", f"{down:.3f}",
                detected, state, 0,
            ])
            log_file.flush()

            if t >= next_print:
                a_str = f"{int(area)}" if area != "" else "----"
                e_str = f"{err_x:+.3f}" if err_x != "" else "  ----"
                print(f"t={t:6.2f}s  {state:9s}  area={a_str:>6s}  "
                      f"err_x={e_str}  fwd={fwd:.2f}  yaw={yaw_rate:+6.1f}")
                next_print += 1.0

            cv2.imshow("Visual Pursuit", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                print("\n[user] stopped with q")
                break
            await asyncio.sleep(DT)

    finally:
        log_file.flush()
        log_file.close()
        print(f"[LOG] written to {LOG_FILE}")

        if target_task is not None:
            target_task.cancel()

        for d, lbl in ((pursuer, "PURSUER"), (target, "TARGET")):
            try:
                await d.offboard.stop()
            except Exception:
                pass
            try:
                await d.action.land()
                print(f"[{lbl}] landing")
            except Exception:
                pass

        cv2.destroyAllWindows()
        print("RESULT:", "VISUAL INTERCEPT ACHIEVED" if intercepted
              else "no intercept")


if __name__ == "__main__":
    asyncio.run(main())
