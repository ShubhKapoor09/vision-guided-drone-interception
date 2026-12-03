# Stage 1 · Trajectory Tracking

Closed-loop tracking of a continuously moving **figure-eight reference** by a single PX4 quadrotor. This stage set up the **feedforward + PD feedback** controller structure that every later stage reuses.

```text
v_cmd = v_ref(t)  +  Kp · (p_ref − p)  +  Kd · (v_ref − v)
        └─ analytic feedforward ─┘  └──────── feedback ────────┘
```

## Results

| Metric | Value |
|---|---|
| Samples | 273 (≈ 14 s at 20 Hz) |
| **RMS tracking error** (logged `error_m`) | **0.539 m** |
| Max error | 0.849 m |
| Samples within 1 m | **100 %** |

> `code/trajectory_analysis.py` recomputes error from the logged positions and reports 0.585 m RMS (see `data/trajectory_metrics.txt`). The 0.539 m figure in the report is the RMS of the controller's own logged `error_m` column. Both values come from the same CSV.

<img src="figures/01_desired_vs_actual_path.png" width="49%"/> <img src="figures/02_tracking_error.png" width="49%"/>
<img src="figures/03_velocity_commands.png" width="60%"/>

## Files

| File | Description |
|---|---|
| `code/trajectory_controller.py` | Feedforward + PD controller over MAVSDK Offboard (NED velocity) |
| `code/trajectory_analysis.py` | Regenerates metrics and figures from the CSV |
| `data/trajectory_tracking_log.csv` | Raw 20 Hz flight log |
| `data/trajectory_metrics.txt` | Computed metrics |

```bash
cd data && python ../code/trajectory_analysis.py
```
