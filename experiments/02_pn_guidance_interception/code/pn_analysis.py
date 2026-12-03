#!/usr/bin/env python3
import csv, math, shutil, statistics, sys
from pathlib import Path
import matplotlib.pyplot as plt

inp = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("pursuit_log_LAYER1_RUN1.csv")
out = Path("pn_pursuit_results")
out.mkdir(exist_ok=True)
if not inp.exists(): raise SystemExit(f"CSV not found: {inp}")

with inp.open(newline='') as f: rows = list(csv.DictReader(f))
req = {"t","range_m","los_deg","los_rate","cmd_vn","cmd_ve","pur_n","pur_e","tgt_n","tgt_e"}
missing = req - set(rows[0])
if missing: raise SystemExit(f"Missing columns: {sorted(missing)}")

def col(k): return [float(r[k]) for r in rows]
t, rng, los, lr = map(col, ["t","range_m","los_deg","los_rate"])
vn, ve = map(col, ["cmd_vn","cmd_ve"])
pn, pe = map(col, ["pur_n","pur_e"])
tn, te = map(col, ["tgt_n","tgt_e"])
speed = [math.hypot(a,b) for a,b in zip(vn,ve)]
pos_range = [math.hypot(a-b,c-d) for a,b,c,d in zip(tn,pn,te,pe)]
range_diff = [abs(a-b) for a,b in zip(rng,pos_range)]
imin = min(range(len(rng)), key=rng.__getitem__)
i08 = next((i for i,x in enumerate(rng) if x < 0.8), None)
i1 = next((i for i,x in enumerate(rng) if x < 1.0), None)
i2 = next((i for i,x in enumerate(rng) if x < 2.0), None)
target_dist = sum(math.hypot(tn[i]-tn[i-1], te[i]-te[i-1]) for i in range(1,len(t)))
pursuer_dist = sum(math.hypot(pn[i]-pn[i-1], pe[i]-pe[i-1]) for i in range(1,len(pn)))

def finish(name):
    plt.tight_layout()
    plt.savefig(out/name, dpi=180)
    plt.close()

plt.figure(figsize=(10,6)); plt.plot(t,rng); plt.axhline(0.8,ls='--',label='Intercept threshold (0.8 m)'); plt.xlabel('Time (s)'); plt.ylabel('Range (m)'); plt.title('guidance-based pursuit - Range to Target vs Time'); plt.grid(True,alpha=.3); plt.legend(); finish('01_range_vs_time.png')
plt.figure(figsize=(10,6)); plt.plot(t,los); plt.xlabel('Time (s)'); plt.ylabel('LOS angle (deg)'); plt.title('guidance-based pursuit - Line-of-Sight Angle vs Time'); plt.grid(True,alpha=.3); finish('02_los_angle_vs_time.png')
plt.figure(figsize=(10,6)); plt.plot(t,lr); plt.axhline(0,ls='--'); plt.xlabel('Time (s)'); plt.ylabel('LOS rate (rad/s)'); plt.title('guidance-based pursuit - Line-of-Sight Rate vs Time'); plt.grid(True,alpha=.3); finish('03_los_rate_vs_time.png')
plt.figure(figsize=(9,8)); plt.plot(te,tn,label='Target'); plt.plot(pe,pn,label='Pursuer'); plt.scatter([te[0]],[tn[0]],label='Target start'); plt.scatter([pe[0]],[pn[0]],label='Pursuer start'); plt.scatter([te[imin]],[tn[imin]],label='Closest target'); plt.scatter([pe[imin]],[pn[imin]],label='Closest pursuer'); plt.xlabel('East (m)'); plt.ylabel('North (m)'); plt.title('guidance-based pursuit - Target and Pursuer Trajectories'); plt.axis('equal'); plt.grid(True,alpha=.3); plt.legend(); finish('04_target_vs_pursuer_trajectory.png')
plt.figure(figsize=(10,6)); plt.plot(t,vn,label='North velocity command'); plt.plot(t,ve,label='East velocity command'); plt.plot(t,speed,label='Horizontal command speed'); plt.xlabel('Time (s)'); plt.ylabel('Velocity (m/s)'); plt.title('guidance-based pursuit - Pursuer Velocity Commands'); plt.grid(True,alpha=.3); plt.legend(); finish('05_commanded_velocity.png')

shutil.copy2(inp,out/inp.name)

(out/'pn_pursuit_metrics.txt').write_text(f'''GUIDANCE-BASED PURSUIT - PURSUIT / INTERCEPTION\n\nParameters\nNAV_CONSTANT = 4.0\nPURSUER_SPEED = 3.0 m/s\nINTERCEPT_RADIUS = 0.8 m\nCONTROL_HZ = 20 Hz\n\nRun summary\nSamples: {len(t)}\nLogged duration: {t[-1]:.3f} s\nInitial logged range: {rng[0]:.3f} m\nMinimum logged range: {min(rng):.3f} m\nFinal logged range: {rng[-1]:.3f} m\nTime of minimum: {t[imin]:.3f} s\nFirst below 2 m: {t[i2]:.3f} s\nFirst below 1 m: {t[i1]:.3f} s\nFirst below 0.8 m: {t[i08]:.3f} s\nMaximum |LOS rate|: {max(abs(x) for x in lr):.4f} rad/s\nRMS LOS rate: {math.sqrt(statistics.mean(x*x for x in lr)):.4f} rad/s\nAverage command speed: {statistics.mean(speed):.4f} m/s\nMaximum command speed: {max(speed):.4f} m/s\nTarget distance: {target_dist:.3f} m\nPursuer distance: {pursuer_dist:.3f} m\nMean range consistency error: {statistics.mean(range_diff):.6f} m\nMaximum range consistency error: {max(range_diff):.6f} m\n''')

(out/'README.txt').write_text('guidance-based pursuit real-run evidence package. Run pn_pursuit_analysis.py with pursuit_log_LAYER1_RUN1.csv.\\nDo not fabricate unlogged metrics. Keep the initial-range/frame-validation caveat in the report.\\n')
(out/'pn_pursuit_claude_notes.txt').write_text('guidance-based pursuit report notes: include PN concept, range-vs-time, LOS-rate, intercept time, target/pursuer trajectories, commanded velocity, exact parameters, debugging history, and the coordinate-frame validation caveat.\\n')