# Stage 4 · Vision-Guided Interception 🎯

**The main result.** The camera-equipped pursuer acquires and intercepts the manoeuvring target **using camera imagery alone**. No target telemetry enters the guidance path.

```text
err_x    = (cx − w/2) / (w/2)
yaw_rate = clip(K_YAW · err_x, ±60 °/s)           K_YAW = 70
fwd      = clip(K_FWD · (1 − area/A*), 0, 3 m/s)   K_FWD = 2.5,  A* = 40 000 px
INTERCEPT when area > A*
```

## Results

| Metric | Value |
|---|---|
| Time to first detection | 6.46 s |
| Frames with detection | 77 / 177 (**43.5 %**) |
| Reacquisitions | 2 |
| Area at acquisition → intercept | 6 014 px → **40 164 px** (6.68×) |
| **Visual intercept** | **t = 11.36 s** |

<img src="figures/02_target_area_vs_time.png" width="49%"/> <img src="figures/01_image_error_vs_time.png" width="49%"/>
<img src="figures/03_detection_continuity.png" width="49%"/> <img src="figures/04_yaw_rate.png" width="49%"/>

<img src="screenshots/01_intercept_terminal_output.png" width="49%"/> <img src="screenshots/03_gazebo_world_entities.png" width="49%"/>

## Files

| File | Description |
|---|---|
| `code/vision_pursuit_controller.py` | Detection, state machine, command generation, logging |
| `code/vision_pursuit_analysis.py` | Regenerates the metrics and all figures from the raw log |
| `code/marker_slaving.py` | Holds the visual marker on the target (separate process, see note below) |
| `code/visual_marker.sdf` | Marker model |
| `data/vision_pursuit_log.csv` | 177-sample flight log at 20 Hz, the source of every reported number |

```bash
python code/vision_pursuit_analysis.py data/vision_pursuit_log.csv
```

> **About the marker.** The simulated airframe has no high-contrast surface, so a separate process holds a red marker on the target to give it a visual signature. That process passes nothing to the guidance controller, which subscribes only to its own camera topic. The marker works like paint on the target aircraft. It is not a data channel to the pursuer.
