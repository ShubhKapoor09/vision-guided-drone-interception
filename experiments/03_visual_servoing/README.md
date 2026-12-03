# Stage 3 · Visual Servoing

A single aircraft controls its own motion from **image-space error alone**. It detects a static red target with an HSV colour threshold and drives the centroid to the image centre. This validates the **perception chain** (Gazebo camera → OpenCV → MAVSDK command) independently of guidance.

**Result:** stable centred hold with steady-state normalised image error **< 0.01**.

<img src="screenshots/01_visual_servo_centered_state.png" width="85%"/>

## Files

| File | Description |
|---|---|
| `code/visual_servo_controller.py` | Image-error → body-velocity / yaw-rate servo controller |
| `code/camera_bridge_test.py` | Camera transport diagnostic, used to verify the image pipeline before flight |
| `screenshots/01_visual_servo_centered_state.png` | Steady state: aircraft in flight with the detection overlay and numeric readout |

This stage produced no CSV log. The evidence is the preserved screenshot and the terminal readout it contains.
