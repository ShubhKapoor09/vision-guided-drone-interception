<div align="center">

# 🛩️ Vision-Guided Autonomous Interception of a Manoeuvring Aerial Target

**A drone that finds, tracks and intercepts a second, moving drone using only its onboard camera.**
**No target telemetry and no shared position data are used.**

*Summer Research Internship · Department of Aerospace Engineering, **IIT Kanpur** · Summer 2026*
*Supervisor: Prof. Abhishek*

![PX4](https://img.shields.io/badge/PX4-SITL-2C3E50?style=for-the-badge&logo=drone&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113?style=for-the-badge)
![MAVSDK](https://img.shields.io/badge/MAVSDK-Python-1E88E5?style=for-the-badge)
![OpenCV](https://img.shields.io/badge/OpenCV-Vision-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10+-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?style=for-the-badge&logo=ubuntu&logoColor=white)

[📄 **Read the Report**](report/Internship_Report.pdf) · [🎞️ **Slides**](report/Presentation.pdf) · [🧪 **Experiments**](experiments/) · [📊 **Results**](#-results-at-a-glance)

<img src="docs/images/result_slide.jpg" width="92%" alt="Autonomous interception at 11.36 s: terminal output and target-area growth"/>

</div>

---

## 📌 Overview

Intercepting a moving aircraft with passive vision alone is the core capability behind **counter-UAV systems**, **autonomous formation flight**, and **vision-based docking and recovery**. Three things make it hard:

| Challenge | Why it matters | How this project solves it |
|---|---|---|
| 🎯 **The target moves** | Flying at where it *is* produces a tail-chase that never closes | Feedforward + **Proportional Navigation** guidance |
| 📏 **Range is unobservable** | A single camera gives bearing, not distance | Detected **pixel area as an inverse-range proxy** |
| 👁️ **Perception is unreliable** | The target keeps leaving the frame | A **detection state machine** (acquire → track → hold → search) |

Two independent **PX4 SITL** flight controllers share one **Gazebo** world. The *target* flies a continuous figure-eight. The *pursuer* has a forward-facing monocular camera, and it must acquire, track and intercept the target **from pixels alone**.

---

## 🏆 Results at a Glance

<div align="center">

| Stage | Capability | Information available | Key result |
|:---:|---|---|---|
| **1** | Trajectory tracking | Own state only | **0.539 m RMS** error · 100 % of samples within 1 m |
| **2** | Guidance interception (PN) | Full target position | **49.5 m → 0.77 m** in 20.23 s |
| **3** | Visual servoing | Camera only, static target | Steady-state image error **< 0.01** |
| **4** | **Vision-guided interception** | **Camera only, manoeuvring target** | 🎯 **Intercept at 11.36 s** |

</div>

> The target was visible in only **43.5 % of camera frames**, with two complete track losses and reacquisitions, and the interception still succeeded. That robustness comes from the detection state machine.

<p align="center"><img src="docs/images/time_to_intercept.jpg" width="48%" alt="Time to intercept: guidance vs vision"/></p>

---

## 🧠 System Architecture

```mermaid
flowchart LR
    subgraph T["🟦 Target Vehicle"]
        T1[PX4 SITL · instance 0<br/>MAVLink 14540]
        T2[Figure-eight<br/>generator]
        T2 --> T1
    end
    subgraph G["🟩 Gazebo Harmonic"]
        G1[Physics · sensors · rendering]
        G2[Simulated monocular camera]
    end
    subgraph P["🟥 Pursuer Vehicle"]
        P1[Vision guidance controller<br/>OpenCV HSV → centroid, area]
        P2[PX4 SITL · instance 1<br/>MAVLink 14541]
        P1 -- velocity + yaw-rate --> P2
    end
    T1 --> G1
    P2 --> G1
    G2 -- image only --> P1
```

**Information isolation:** the pursuer's controller subscribes *only* to its own camera topic. The target's position never enters its address space. This is enforced by the code structure, not by convention.

<details>
<summary><b>🔁 The 20 Hz guidance loop and detection state machine</b> (click to expand)</summary>

<br/>

<img src="docs/images/control_loop_slide.jpg" width="90%" alt="Control loop"/>

```mermaid
stateDiagram-v2
    [*] --> SEARCH
    SEARCH --> ACQUIRING: blob detected
    ACQUIRING --> TRACK: 3 consecutive frames
    ACQUIRING --> SEARCH: lost
    TRACK --> HOLD: target leaves frame
    HOLD --> TRACK: reacquired < 0.5 s
    HOLD --> SEARCH: lost > 0.5 s
    TRACK --> INTERCEPT: area > 40 000 px
    INTERCEPT --> [*]
```

**Control laws**

```text
err_x    = (cx − w/2) / (w/2)
yaw_rate = clip(K_YAW · err_x,            ±60 °/s)
fwd      = clip(K_FWD · (1 − area / A*),   0 … 3 m/s)
intercept when area > A* = 40 000 px
```

<img src="docs/images/architecture_slide.jpg" width="90%" alt="Architecture slide"/>

</details>

---

## 🧪 The Four Stages

Each capability was proven on its own before the next one was added. Because of this, the final integration stayed debuggable.

### Stage 1: Trajectory Tracking  ·  [`experiments/01_trajectory_tracking`](experiments/01_trajectory_tracking)
An analytic **feedforward + PD feedback** controller tracks a continuously moving figure-eight reference. The same controller structure is reused in every later stage.

<img src="experiments/01_trajectory_tracking/figures/01_desired_vs_actual_path.png" width="48%"/> <img src="experiments/01_trajectory_tracking/figures/02_tracking_error.png" width="48%"/>

### Stage 2: Proportional-Navigation Interception  ·  [`experiments/02_pn_guidance_interception`](experiments/02_pn_guidance_interception)
Two aircraft. The pursuer drives the **line-of-sight rate to zero** (`a = N · Vc · λ̇`, N = 4), which isolates the guidance problem from perception.

<img src="experiments/02_pn_guidance_interception/figures/03_flight_paths.png" width="48%"/> <img src="experiments/02_pn_guidance_interception/figures/01_range_to_target.png" width="48%"/>

### Stage 3: Visual Servoing  ·  [`experiments/03_visual_servoing`](experiments/03_visual_servoing)
A single aircraft controls its own motion from **image-space error alone**, which validates the camera → detection → command chain.

<img src="experiments/03_visual_servoing/screenshots/01_visual_servo_centered_state.png" width="70%"/>

### Stage 4: Vision-Guided Interception 🎯  ·  [`experiments/04_vision_guided_interception`](experiments/04_vision_guided_interception)
All shared state is removed. Image error drives yaw and apparent target area drives closure. **Intercept at t = 11.36 s, with detected area 40 164 px (6.68× growth).**

<img src="experiments/04_vision_guided_interception/figures/02_target_area_vs_time.png" width="48%"/> <img src="experiments/04_vision_guided_interception/figures/03_detection_continuity.png" width="48%"/>
<img src="experiments/04_vision_guided_interception/screenshots/02_camera_detection_overlay.png" width="97%"/>

---

## 🐞 Engineering Faults Diagnosed

Each fault was traced from **logged flight evidence to its root cause** and fixed with a minimal, verified change. No parameter search was used.

| # | Symptom | Root cause | Fix |
|---|---|---|---|
| 1 | Altitude diverged instead of holding | An inverted sign convention turned the altitude loop into **positive feedback** | Corrected the sign and verified it against the flight log ([`dev_history/verify_altitude_fix.py`](experiments/dev_history/verify_altitude_fix.py)) |
| 2 | Both vehicles reported identical telemetry | Two `mavsdk_server` instances **collided on the same gRPC port** | Gave each vehicle its own server port (50051 / 50052) |
| 3 | Arming was refused | Vehicle was armed in Offboard mode **before any setpoint stream existed** | Re-ordered to *stream → offboard.start() → arm → climb*. No safety check was disabled |

---

## 📁 Repository Structure

```text
vision-guided-drone-interception/
├── report/
│   ├── Internship_Report.pdf          ← final internship report
│   ├── Presentation.pdf / .pptx       ← viva / review slides
│   └── latex_source/                  ← full LaTeX source of the report
├── experiments/
│   ├── 01_trajectory_tracking/        ← feedforward + PD tracker
│   ├── 02_pn_guidance_interception/   ← Proportional Navigation pursuit
│   ├── 03_visual_servoing/            ← image-space servo control
│   ├── 04_vision_guided_interception/ ← ★ final result
│   │   ├── code/        controller · analysis · marker model
│   │   ├── data/        raw 20 Hz flight logs + computed metrics
│   │   ├── figures/     plots regenerated from the logs
│   │   └── screenshots/ terminal, camera overlay, Gazebo world
│   └── dev_history/                   ← earlier iterations and fault-fix evidence
├── docs/images/
├── requirements.txt
└── LICENSE
```

---

## ▶️ Reproducing the Results

Every number in the report can be **regenerated from the raw CSV logs**. Python is the only requirement:

```bash
pip install -r requirements.txt

# Stage 4: vision-guided interception metrics and figures
cd experiments/04_vision_guided_interception
python code/vision_pursuit_analysis.py data/vision_pursuit_log.csv

# Stage 2: PN interception
cd ../02_pn_guidance_interception
python code/pn_analysis.py data/pn_pursuit_log.csv
```

<details>
<summary><b>Running the live simulation</b></summary>

Requires Ubuntu 22.04, [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) (SITL), Gazebo Harmonic and the Gazebo Python bindings (`gz.transport13`, `gz.msgs10`).

1. Launch two PX4 SITL instances in a shared Gazebo world: `x500` (target, MAVLink port 14540) and `x500_mono_cam` (pursuer, port 14541).
2. Spawn the visual marker: [`visual_marker.sdf`](experiments/04_vision_guided_interception/code/visual_marker.sdf).
3. Start the marker process: `python3 code/marker_slaving.py`
4. Run the controller: `python3 code/vision_pursuit_controller.py`

</details>

---

## ⚠️ Limitations and Future Work

**Limitations:** all results come from simulation. The vision result rests on a single successful run. Detection uses colour thresholding against a cooperative marker. Pixel area is a range *proxy*, not a calibrated range measurement.

**Next steps:**
- [ ] Kalman / α-β filtered LOS rate → true **vision-based PN**
- [ ] Learned detector (e.g. YOLO) → intercept an **unmarked** target
- [ ] Monte-Carlo trials → intercept-time **statistics**
- [ ] Stereo / depth camera → real range measurement
- [ ] Evasive target → **pursuit–evasion** game
- [ ] ROS 2 node architecture → companion-computer **hardware** deployment

---

## 🙏 Acknowledgements

Thanks to **Prof. Abhishek** (Dept. of Aerospace Engineering, IIT Kanpur) for supervising this work, and to **The LNM Institute of Information Technology, Jaipur**. This project is built on the open-source **PX4**, **Gazebo**, **MAVSDK** and **OpenCV** projects.

<div align="center">

**Shubh Kapoor** · B.Tech + M.Tech (Dual Degree), Electronics & Communication Engineering · LNMIIT Jaipur

⭐ *If you found this interesting, consider starring the repo!*

</div>
