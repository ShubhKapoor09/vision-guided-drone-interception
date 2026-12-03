#!/usr/bin/env python3
"""
======================================================================
 VISUAL SERVOINGa : CAMERA BRIDGE TEST  (run this BEFORE the servoing script)
======================================================================
PURPOSE
  Prove that camera frames from Gazebo actually reach Python and
  OpenCV. Do NOT move on to visual servoing until this shows a live
  window with the camera view. This isolates the single riskiest
  step (getting pixels into Python) from the control logic.

HOW IT WORKS (Path B : direct Gazebo transport, no ROS 2)
  The camera-equipped model publishes an image on a Gazebo topic
  such as:
      /world/default/model/x500_mono_cam_0/link/camera_link/sensor/imager/image
  The exact topic depends on the model; find it live with:
      gz topic -l | grep image
  We subscribe to that topic through the Gazebo Transport Python
  binding, convert the raw bytes into a NumPy array, and hand it to
  OpenCV.

IF THE gz TRANSPORT PYTHON BINDING IS NOT AVAILABLE
  Some PX4/Gazebo installs ship `gz` transport for C++ only. The
  most reliable fallback that needs no ROS 2 is to bridge the image
  to a plain UDP/shared source using the `gz topic` CLI is NOT
  enough for image bytes, so this script also includes a second
  method: read frames that a companion `gz` image bridge writes to
  a named pipe / v4l2 loopback. For the demo, the Python-binding
  path below is tried first and is usually present on Gazebo
  Harmonic shipped with recent PX4.

SETUP GATE
  If you cannot get a window showing the camera view within ~45
  minutes, stop and fall back: use a webcam or a static test video
  with cv2.VideoCapture(0) so the Layer-2 servoing logic can still
  be developed and demonstrated against SOMETHING. The control code
  in visual_servo_visual_servo.py does not care where the frame comes from.
======================================================================
"""

import sys
import numpy as np
import cv2

# ----------------------------------------------------------------------
# METHOD 1 : Gazebo Transport Python binding (preferred, Path B)
# ----------------------------------------------------------------------
def run_gz_transport(topic):
    try:
        from gz.transport13 import Node          # Gazebo Harmonic
        from gz.msgs10.image_pb2 import Image
    except ImportError:
        try:
            from gz.transport12 import Node       # Gazebo Garden
            from gz.msgs9.image_pb2 import Image
        except ImportError:
            return False   # binding not available, caller will fall back

    latest = {"frame": None}

    def cb(msg: "Image"):
        # RGB8 is the usual X500 mono-cam format; adjust if needed
        data = np.frombuffer(msg.data, dtype=np.uint8)
        try:
            img = data.reshape((msg.height, msg.width, 3))
            latest["frame"] = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        except ValueError:
            # some cameras publish mono; reshape accordingly
            latest["frame"] = data.reshape((msg.height, msg.width))

    node = Node()
    if not node.subscribe(Image, topic, cb):
        print(f"could not subscribe to {topic}")
        return False

    print("subscribed. Press q in the window to quit.")
    while True:
        if latest["frame"] is not None:
            cv2.imshow("Gazebo camera (Path B)", latest["frame"])
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
    cv2.destroyAllWindows()
    return True


# ----------------------------------------------------------------------
# METHOD 2 : fallback source so control logic can still be built
# ----------------------------------------------------------------------
def run_fallback(source=0):
    print("FALLBACK: using cv2.VideoCapture so you can still develop "
          "the servoing logic.")
    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        print("no fallback source available either. Provide a video file path.")
        return
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        cv2.imshow("Fallback camera source", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    # pass the topic you found with:  gz topic -l | grep image
    topic = sys.argv[1] if len(sys.argv) > 1 else \
        "/world/default/model/x500_mono_cam_0/link/camera_link/sensor/imager/image"
    print(f"trying Gazebo topic: {topic}")
    if not run_gz_transport(topic):
        run_fallback()
