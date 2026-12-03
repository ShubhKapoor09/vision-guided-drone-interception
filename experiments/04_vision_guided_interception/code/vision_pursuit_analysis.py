#!/usr/bin/env python3
"""
Post-flight analysis for the vision-guided pursuit run.

Reads the flight log, computes performance metrics, and writes the figures used
in the report. Metrics are only reported where the log supports them; if a run
did not reach intercept, that is stated rather than inferred.

Usage:
    python3 vision_pursuit_analysis.py [vision_pursuit_log.csv]
"""
import csv
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

LOG = sys.argv[1] if len(sys.argv) > 1 else "vision_pursuit_log.csv"


def fnum(v):
    """Blank-safe float."""
    if v is None or v == "":
        return None
    try:
        return float(v)
    except ValueError:
        return None


rows = []
with open(LOG, newline="") as f:
    for r in csv.DictReader(f):
        rows.append(r)

if not rows:
    print(f"ERROR: {LOG} is empty.")
    sys.exit(1)

t = [fnum(r["t"]) for r in rows]
area = [fnum(r["area"]) for r in rows]
err_x = [fnum(r["err_x"]) for r in rows]
err_y = [fnum(r.get("err_y")) for r in rows]
yaw = [fnum(r["yaw_rate"]) for r in rows]
fwd = [fnum(r["fwd"]) for r in rows]
det = [int(fnum(r["detected"]) or 0) for r in rows]
state = [r.get("state", "") for r in rows]
intercept_flags = [int(fnum(r.get("intercept")) or 0) for r in rows]

n = len(rows)
duration = t[-1] if t[-1] is not None else 0.0

# ---------------- metrics ----------------
detected_rows = [i for i in range(n) if det[i] == 1]
first_det_t = t[detected_rows[0]] if detected_rows else None

track_rows = [i for i in range(n) if state[i] == "TRACK"]
areas_tracked = [area[i] for i in track_rows if area[i] is not None]

intercept_rows = [i for i in range(n) if intercept_flags[i] == 1]
intercept_t = t[intercept_rows[0]] if intercept_rows else None

dropout_pct = 100.0 * (n - len(detected_rows)) / n if n else 0.0

# reacquisitions: transitions from not-detected to detected
reacq = 0
for i in range(1, n):
    if det[i] == 1 and det[i - 1] == 0:
        reacq += 1

yaws = [y for y in yaw if y is not None]
fwds = [f for f in fwd if f is not None]
errxs = [e for e in err_x if e is not None]

lines = []
lines.append("VISION-GUIDED PURSUIT: RUN METRICS")
lines.append("=" * 55)
lines.append(f"Log file:                    {LOG}")
lines.append(f"Total samples:               {n}")
lines.append(f"Run duration:                {duration:.2f} s")
lines.append("")
lines.append("DETECTION")
lines.append("-" * 55)
lines.append(f"Frames with detection:       {len(detected_rows)} ({100-dropout_pct:.1f} %)")
lines.append(f"Detection dropout:           {dropout_pct:.1f} %")
lines.append(f"Reacquisitions:              {reacq}")
if first_det_t is not None:
    lines.append(f"Time to first detection:     {first_det_t:.2f} s")
else:
    lines.append("Time to first detection:     NEVER DETECTED")
lines.append("")
lines.append("CLOSURE (blob area as inverse range proxy)")
lines.append("-" * 55)
if areas_tracked:
    # The intercept sample is labelled INTERCEPT, not TRACK, so it is excluded
    # from areas_tracked. Both figures are reported to avoid ambiguity.
    area_at_intercept = area[intercept_rows[0]] if intercept_rows else None
    lines.append(f"Area at acquisition:         {areas_tracked[0]:.0f} px")
    lines.append(f"Final area while tracking:   {areas_tracked[-1]:.0f} px")
    growth = areas_tracked[-1] / areas_tracked[0] if areas_tracked[0] else 0
    lines.append(f"Growth during tracking:      {growth:.2f}x")
    if area_at_intercept is not None:
        g2 = area_at_intercept / areas_tracked[0] if areas_tracked[0] else 0
        lines.append(f"Area at intercept:           {area_at_intercept:.0f} px")
        lines.append(f"Total closure factor:        {g2:.2f}x")
else:
    lines.append("No TRACK-state samples: closure not measurable.")
lines.append("")
lines.append("CONTROL COMMANDS")
lines.append("-" * 55)
if yaws:
    lines.append(f"Max |yaw rate|:              {max(abs(y) for y in yaws):.1f} deg/s")
if fwds:
    lines.append(f"Max forward velocity:        {max(fwds):.2f} m/s")
    lines.append(f"Mean forward (TRACK only):   "
                 f"{sum(fwd[i] for i in track_rows)/len(track_rows):.2f} m/s"
                 if track_rows else "Mean forward: n/a")
if errxs:
    lines.append(f"Max |image x-error|:         {max(abs(e) for e in errxs):.3f}")
    lines.append(f"Mean |image x-error|:        {sum(abs(e) for e in errxs)/len(errxs):.3f}")
lines.append("")
lines.append("OUTCOME")
lines.append("-" * 55)
if intercept_t is not None:
    lines.append(f"VISUAL INTERCEPT at:         {intercept_t:.2f} s")
else:
    lines.append("No visual intercept recorded in this log.")

report = "\n".join(lines)
print(report)
with open("vision_pursuit_metrics.txt", "w") as f:
    f.write(report + "\n")

# ---------------- plots ----------------
def tidy(ax, xl, yl, title):
    ax.set_xlabel(xl); ax.set_ylabel(yl); ax.set_title(title)
    ax.grid(alpha=0.3)

# 1. image x-error
fig, ax = plt.subplots(figsize=(9, 4))
tt = [t[i] for i in range(n) if err_x[i] is not None]
ee = [err_x[i] for i in range(n) if err_x[i] is not None]
ax.plot(tt, ee, lw=1.6, color="#c1121f")
ax.axhline(0, color="gray", lw=0.8)
ax.fill_between([min(tt) if tt else 0, max(tt) if tt else 1], -0.05, 0.05,
                color="green", alpha=0.10, label="centred band")
tidy(ax, "Time (s)", "Normalised image x-error", "Horizontal Image Error vs Time")
ax.legend()
fig.tight_layout(); fig.savefig("01_image_error_vs_time.png", dpi=140); plt.close()

# 2. blob area
fig, ax = plt.subplots(figsize=(9, 4))
ta = [t[i] for i in range(n) if area[i] is not None]
aa = [area[i] for i in range(n) if area[i] is not None]
ax.plot(ta, aa, lw=1.8, color="#2e7d32")
ax.axhline(40000, ls="--", color="gray", label="Intercept threshold = 40 000 px")
tidy(ax, "Time (s)", "Detected target area (px)",
     "Detected Target Area vs Time (inverse range proxy)")
ax.legend()
fig.tight_layout(); fig.savefig("02_target_area_vs_time.png", dpi=140); plt.close()

# 3. yaw rate
fig, ax = plt.subplots(figsize=(9, 4))
ax.plot(t, yaw, lw=1.5, color="#6a1b9a")
ax.axhline(60, ls="--", color="gray", lw=0.8, label="+/- MAX_YAWRATE")
ax.axhline(-60, ls="--", color="gray", lw=0.8)
tidy(ax, "Time (s)", "Yaw rate command (deg/s)", "Yaw Rate Command vs Time")
ax.legend()
fig.tight_layout(); fig.savefig("03_yaw_rate.png", dpi=140); plt.close()

# 4. forward velocity
fig, ax = plt.subplots(figsize=(9, 4))
ax.plot(t, fwd, lw=1.8, color="#c98a00")
ax.axhline(3.0, ls="--", color="gray", lw=0.8, label="MAX_FWD = 3.0")
tidy(ax, "Time (s)", "Forward velocity command (m/s)",
     "Forward Velocity Command vs Time")
ax.legend()
fig.tight_layout(); fig.savefig("04_forward_velocity.png", dpi=140); plt.close()

# 5. detection state
fig, ax = plt.subplots(figsize=(9, 3))
ax.fill_between(t, det, step="post", alpha=0.7, color="#1f4e79")
ax.set_yticks([0, 1]); ax.set_yticklabels(["lost", "detected"])
tidy(ax, "Time (s)", "", "Detection Continuity vs Time")
fig.tight_layout(); fig.savefig("03_detection_continuity.png", dpi=140); plt.close()

print("\nPlots written:")
for p in ["01_image_error_vs_time.png", "02_target_area_vs_time.png", "03_yaw_rate.png",
          "04_forward_velocity.png", "03_detection_continuity.png"]:
    print("  " + p)
print("Metrics written: vision_pursuit_metrics.txt")
