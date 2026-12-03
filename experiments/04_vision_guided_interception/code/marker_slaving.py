#!/usr/bin/env python3

import time
import threading

from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean

WORLD = "/world/default"
TARGET = "x500_0"
MARKER = "red_target"

# Marker is held 0.8 m above the target model origin so it clears the airframe.
MARKER_Z_OFFSET = 0.8

node = Node()
lock = threading.Lock()

latest_pose = None


def pose_callback(msg: Pose_V):
    global latest_pose

    with lock:
        for pose in msg.pose:
            if pose.name == TARGET:
                latest_pose = pose
                return


print("[MARKER] Subscribing to target pose...")
if not node.subscribe(Pose_V, f"{WORLD}/dynamic_pose/info", pose_callback):
    print("[MARKER] dynamic_pose/info subscription failed.")
    print("[MARKER] Trying /world/default/pose/info instead...")

    if not node.subscribe(Pose_V, f"{WORLD}/pose/info", pose_callback):
        raise RuntimeError("Could not subscribe to either Gazebo pose topic.")

print(f"[MARKER] Following {TARGET} -> {MARKER}")
print("[MARKER] Press Ctrl+C to stop.")

last_update = 0.0

try:
    while True:
        with lock:
            target_pose = latest_pose

        if target_pose is not None:
            req = Pose()
            req.name = MARKER

            req.position.x = target_pose.position.x
            req.position.y = target_pose.position.y
            req.position.z = target_pose.position.z + MARKER_Z_OFFSET

            req.orientation.CopyFrom(target_pose.orientation)

            try:
                result, response = node.request(
                    f"{WORLD}/set_pose",
                    req,
                    Pose,
                    Boolean,
                    500
                )

                now = time.time()
                if result and now - last_update >= 1.0:
                    print(
                        f"[MARKER] x={req.position.x:.2f} "
                        f"y={req.position.y:.2f} "
                        f"z={req.position.z:.2f}"
                    )
                    last_update = now

            except Exception as exc:
                now = time.time()
                if now - last_update >= 2.0:
                    print(f"[MARKER] set_pose request failed: {exc}")
                    last_update = now

        time.sleep(0.05)

except KeyboardInterrupt:
    print("\n[MARKER] stopped.")
