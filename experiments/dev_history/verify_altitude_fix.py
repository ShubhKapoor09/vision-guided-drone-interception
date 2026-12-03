#!/usr/bin/env python3
"""
09_verify_altitude_fix.py -- Checks a flight log against:
  (a) the vertical-control success criteria (cmd_vd near zero, altitude held)
  (b) the protected horizontal baseline (must not regress)

Usage:
    python3 09_verify_altitude_fix.py [flight_log_ALTITUDE_FIX.csv]
"""

import csv
import math
import sys

LOG_FILE = sys.argv[1] if len(sys.argv) > 1 else "flight_log_ALTITUDE_FIX.csv"

# Protected baseline, verified from flight_log_SUCCESS.csv (do not edit
# these without re-deriving them from that file).
BASELINE = {
    "rms_error": 0.539,
    "max_error": 0.849,
    "avg_speed": 1.683,
    "max_speed": 2.772,
}
REGRESSION_TOLERANCE = 0.15  # allow 15% drift before flagging for review


def pct_diff(new, base):
    return (new - base) / base * 100.0


def main():
    try:
        with open(LOG_FILE, newline="") as f:
            rows = list(csv.DictReader(f))
    except FileNotFoundError:
        print(f"ERROR: {LOG_FILE} not found. Did Step 6 (the cp command) run?")
        return

    if not rows:
        print(f"ERROR: {LOG_FILE} is empty.")
        return

    if "actual_d" not in rows[0] or "error_down" not in rows[0]:
        print("ERROR: this log doesn't have the new altitude columns "
              "(actual_d, error_down, target_down).")
        print("Are you sure this came from 07_autonomous_controller_v2.py, "
              "not the old baseline script?")
        return

    n = len(rows)
    r = [{k: float(v) for k, v in row.items()} for row in rows]

    # ---------------- Vertical channel ----------------
    cmd_vd = [x["cmd_vd"] for x in r]
    err_d = [x["error_down"] for x in r]

    max_abs_vd = max(abs(v) for v in cmd_vd)
    mean_abs_vd = sum(abs(v) for v in cmd_vd) / n
    max_abs_errd = max(abs(e) for e in err_d)
    mean_abs_errd = sum(abs(e) for e in err_d) / n

    # ---------------- Horizontal channel ----------------
    err_h = [x["error_m"] for x in r]
    rms_h = math.sqrt(sum(e * e for e in err_h) / n)
    max_h = max(err_h)
    speeds = [math.hypot(x["cmd_vn"], x["cmd_ve"]) for x in r]
    avg_sp = sum(speeds) / n
    max_sp = max(speeds)

    print("=" * 60)
    print(f" ALTITUDE FIX VERIFICATION -- {LOG_FILE}")
    print(f" ({n} samples, {r[-1]['t']:.2f}s flight)")
    print("=" * 60)

    print("\n--- VERTICAL CHANNEL (this is what we just fixed) ---")
    print(f"Max |cmd_vd|:     {max_abs_vd:6.3f} m/s   ", end="")
    print("PASS" if max_abs_vd < 1.0 else "FAIL -- still drifting")
    print(f"Mean |cmd_vd|:    {mean_abs_vd:6.3f} m/s   ", end="")
    print("PASS" if mean_abs_vd < 0.3 else "FAIL -- sustained nonzero command")
    print(f"Max |error_down|: {max_abs_errd:6.3f} m     ", end="")
    print("PASS" if max_abs_errd < 1.0 else "FAIL -- altitude not held")
    print(f"Mean |error_down|:{mean_abs_errd:6.3f} m     ", end="")
    print("PASS" if mean_abs_errd < 0.3 else "FAIL -- systematic altitude bias")

    print("\n--- HORIZONTAL CHANNEL (must not regress from baseline) ---")
    print(f"RMS error:    {rms_h:.3f} m  (baseline {BASELINE['rms_error']:.3f} m, "
          f"{pct_diff(rms_h, BASELINE['rms_error']):+.1f}%)  ", end="")
    print("OK" if abs(pct_diff(rms_h, BASELINE['rms_error'])) <= REGRESSION_TOLERANCE * 100 else "REVIEW")

    print(f"Max error:    {max_h:.3f} m  (baseline {BASELINE['max_error']:.3f} m, "
          f"{pct_diff(max_h, BASELINE['max_error']):+.1f}%)  ", end="")
    print("OK" if abs(pct_diff(max_h, BASELINE['max_error'])) <= REGRESSION_TOLERANCE * 100 else "REVIEW")

    print(f"Avg speed:    {avg_sp:.3f} m/s (baseline {BASELINE['avg_speed']:.3f}, "
          f"{pct_diff(avg_sp, BASELINE['avg_speed']):+.1f}%)  ", end="")
    print("OK" if abs(pct_diff(avg_sp, BASELINE['avg_speed'])) <= REGRESSION_TOLERANCE * 100 else "REVIEW")

    print(f"Max speed:    {max_sp:.3f} m/s (baseline {BASELINE['max_speed']:.3f}, "
          f"{pct_diff(max_sp, BASELINE['max_speed']):+.1f}%)  ", end="")
    print("OK" if abs(pct_diff(max_sp, BASELINE['max_speed'])) <= REGRESSION_TOLERANCE * 100 else "REVIEW")

    print("\n" + "=" * 60)
    vertical_ok = max_abs_vd < 1.0 and mean_abs_errd < 0.3
    horizontal_ok = (abs(pct_diff(rms_h, BASELINE['rms_error'])) <= REGRESSION_TOLERANCE * 100
                      and abs(pct_diff(max_h, BASELINE['max_error'])) <= REGRESSION_TOLERANCE * 100)
    if vertical_ok and horizontal_ok:
        print(" RESULT: Altitude fix CONFIRMED. Horizontal baseline preserved.")
    else:
        print(" RESULT: Something needs a closer look -- see FAIL/REVIEW lines above.")
    print("=" * 60)


if __name__ == "__main__":
    main()
