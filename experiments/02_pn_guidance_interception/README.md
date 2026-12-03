# Stage 2 · Proportional-Navigation Interception

Two independent PX4 aircraft. The pursuer intercepts a target flying a figure-eight using **Proportional Navigation** with the target's position available. This isolates the **guidance** problem from perception.

```text
a_cmd = N · Vc · λ̇        (N = 4, pursuer speed 3 m/s, intercept radius 0.8 m)
```

PN drives the **line-of-sight rotation rate to zero**, which puts the pursuer on a collision course. It flies to where the target *will be*, not where it is.

## Results

| Metric | Value |
|---|---|
| Initial range | 49.512 m |
| **Final range** | **0.770 m** (inside the 0.8 m intercept radius) |
| **Time to intercept** | **20.23 s** |
| RMS LOS rate | 0.554 rad/s |
| Range-consistency check (logged vs position-derived) | mean error 0.0004 m |

<img src="figures/03_flight_paths.png" width="49%"/> <img src="figures/01_range_to_target.png" width="49%"/>
<img src="figures/02_line_of_sight_rate.png" width="49%"/> <img src="figures/04_commanded_velocity.png" width="49%"/>

## Files

| File | Description |
|---|---|
| `code/pn_pursuit_controller.py` | Two-vehicle PN pursuit controller (MAVSDK, separate gRPC ports per vehicle) |
| `code/pn_analysis.py` | Regenerates metrics and figures from the CSV |
| `data/pn_pursuit_log.csv` | 396-sample engagement log at 20 Hz |
| `data/pn_metrics.txt` · `data/pn_terminal_output.txt` | Metrics and terminal record of the run |

```bash
python code/pn_analysis.py data/pn_pursuit_log.csv
```
