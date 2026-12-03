import csv
import math
import os

import matplotlib.pyplot as plt


LOG_FILE = "flight_log.csv"


def main():

    # ============================================================
    # LOAD LOG
    # ============================================================

    if not os.path.exists(LOG_FILE):
        print(f"ERROR: {LOG_FILE} not found.")
        return

    with open(LOG_FILE, "r", newline="") as f:
        reader = csv.DictReader(f)
        rows = list(reader)

    if not rows:
        print("ERROR: flight_log.csv is empty.")
        return

    # ============================================================
    # EXTRACT DATA
    # ============================================================

    t = []
    target_n = []
    target_e = []
    actual_n = []
    actual_e = []
    error = []

    cmd_vn = []
    cmd_ve = []
    cmd_vd = []

    for row in rows:

        t.append(float(row["t"]))

        target_n.append(float(row["target_n"]))
        target_e.append(float(row["target_e"]))

        actual_n.append(float(row["actual_n"]))
        actual_e.append(float(row["actual_e"]))

        error.append(float(row["error_m"]))

        cmd_vn.append(float(row["cmd_vn"]))
        cmd_ve.append(float(row["cmd_ve"]))
        cmd_vd.append(float(row["cmd_vd"]))

    # ============================================================
    # BASIC FLIGHT INFORMATION
    # ============================================================

    duration = t[-1] - t[0]

    samples = len(t)

    # ============================================================
    # TRACKING ERROR METRICS
    # ============================================================

    mean_error = sum(error) / len(error)

    rms_error = math.sqrt(
        sum(e * e for e in error) / len(error)
    )

    max_error = max(error)

    max_error_index = error.index(max_error)

    max_error_time = t[max_error_index]

    # 95th percentile
    sorted_errors = sorted(error)

    index_95 = int(0.95 * (len(sorted_errors) - 1))

    percentile_95 = sorted_errors[index_95]

    # ============================================================
    # TRACKING QUALITY
    # ============================================================

    within_25cm = sum(
        1 for e in error if e <= 0.25
    )

    within_50cm = sum(
        1 for e in error if e <= 0.50
    )

    within_1m = sum(
        1 for e in error if e <= 1.00
    )

    percent_25cm = 100 * within_25cm / samples
    percent_50cm = 100 * within_50cm / samples
    percent_1m = 100 * within_1m / samples

    # ============================================================
    # COMMAND VELOCITY
    # ============================================================

    commanded_speed = []

    for vn, ve, vd in zip(cmd_vn, cmd_ve, cmd_vd):

        speed = math.sqrt(
            vn * vn +
            ve * ve +
            vd * vd
        )

        commanded_speed.append(speed)

    max_commanded_speed = max(commanded_speed)

    avg_commanded_speed = (
        sum(commanded_speed) /
        len(commanded_speed)
    )

    # ============================================================
    # TRAJECTORY DISTANCE
    # ============================================================

    desired_distance = 0.0
    actual_distance = 0.0

    for i in range(1, len(t)):

        desired_distance += math.sqrt(
            (target_n[i] - target_n[i - 1]) ** 2 +
            (target_e[i] - target_e[i - 1]) ** 2
        )

        actual_distance += math.sqrt(
            (actual_n[i] - actual_n[i - 1]) ** 2 +
            (actual_e[i] - actual_e[i - 1]) ** 2
        )

    # ============================================================
    # PRINT RESULTS
    # ============================================================

    print()
    print("=" * 70)
    print("              AUTONOMOUS FLIGHT PERFORMANCE ANALYSIS")
    print("=" * 70)

    print()
    print("FLIGHT INFORMATION")
    print("-" * 70)

    print(f"Telemetry samples          : {samples}")
    print(f"Flight duration             : {duration:.2f} s")

    print()
    print("POSITION TRACKING")
    print("-" * 70)

    print(f"Mean tracking error         : {mean_error:.3f} m")
    print(f"RMS tracking error          : {rms_error:.3f} m")
    print(f"95th percentile error       : {percentile_95:.3f} m")
    print(f"Maximum tracking error      : {max_error:.3f} m")
    print(f"Maximum error occurred at   : {max_error_time:.2f} s")

    print()
    print("TRACKING QUALITY")
    print("-" * 70)

    print(f"Within 0.25 m               : {percent_25cm:.1f}%")
    print(f"Within 0.50 m               : {percent_50cm:.1f}%")
    print(f"Within 1.00 m               : {percent_1m:.1f}%")

    print()
    print("COMMAND VELOCITY")
    print("-" * 70)

    print(f"Average commanded speed     : {avg_commanded_speed:.3f} m/s")
    print(f"Maximum commanded speed     : {max_commanded_speed:.3f} m/s")

    print()
    print("TRAJECTORY")
    print("-" * 70)

    print(f"Desired trajectory distance : {desired_distance:.2f} m")
    print(f"Actual trajectory distance  : {actual_distance:.2f} m")

    if desired_distance > 0:

        path_ratio = (
            actual_distance /
            desired_distance
        )

        print(f"Actual / desired distance   : {path_ratio:.3f}")

    # ============================================================
    # PERFORMANCE INTERPRETATION
    # ============================================================

    print()
    print("PERFORMANCE INTERPRETATION")
    print("-" * 70)

    if rms_error < 0.30:
        print("Excellent tracking accuracy.")

    elif rms_error < 0.60:
        print("Good tracking accuracy.")

    elif rms_error < 1.00:
        print("Moderate tracking error; controller can be improved.")

    else:
        print("High tracking error; controller requires improvement.")

    # ============================================================
    # PLOT 1: DESIRED VS ACTUAL TRAJECTORY
    # ============================================================

    plt.figure(figsize=(9, 8))

    plt.plot(
        target_e,
        target_n,
        label="Desired trajectory",
        linewidth=2
    )

    plt.plot(
        actual_e,
        actual_n,
        label="Actual X500 trajectory",
        linewidth=2
    )

    plt.scatter(
        target_e[0],
        target_n[0],
        label="Start",
        s=50
    )

    plt.scatter(
        target_e[-1],
        target_n[-1],
        label="End",
        s=50
    )

    plt.xlabel("East position (m)")
    plt.ylabel("North position (m)")

    plt.title(
        "Desired vs Actual Figure-Eight Trajectory"
    )

    plt.grid(True)
    plt.legend()
    plt.axis("equal")

    plt.tight_layout()

    plt.savefig(
        "trajectory_analysis.png",
        dpi=200
    )

    plt.close()

    # ============================================================
    # PLOT 2: TRACKING ERROR
    # ============================================================

    plt.figure(figsize=(10, 5))

    plt.plot(
        t,
        error,
        label="Position tracking error",
        linewidth=2
    )

    plt.axhline(
        0.25,
        linestyle="--",
        label="0.25 m"
    )

    plt.axhline(
        0.50,
        linestyle="--",
        label="0.50 m"
    )

    plt.axhline(
        1.00,
        linestyle="--",
        label="1.00 m"
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Tracking error (m)")

    plt.title(
        "Position Tracking Error vs Time"
    )

    plt.grid(True)
    plt.legend()

    plt.tight_layout()

    plt.savefig(
        "tracking_error_analysis.png",
        dpi=200
    )

    plt.close()

    # ============================================================
    # PLOT 3: COMMAND VELOCITY
    # ============================================================

    plt.figure(figsize=(10, 5))

    plt.plot(
        t,
        cmd_vn,
        label="North velocity command"
    )

    plt.plot(
        t,
        cmd_ve,
        label="East velocity command"
    )

    plt.plot(
        t,
        cmd_vd,
        label="Down velocity command"
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Velocity command (m/s)")

    plt.title(
        "Velocity Commands During Autonomous Flight"
    )

    plt.grid(True)
    plt.legend()

    plt.tight_layout()

    plt.savefig(
        "velocity_commands_analysis.png",
        dpi=200
    )

    plt.close()

    # ============================================================
    # PLOT 4: ERROR + VELOCITY
    # ============================================================

    plt.figure(figsize=(10, 5))

    plt.plot(
        t,
        error,
        label="Tracking error"
    )

    plt.plot(
        t,
        commanded_speed,
        label="Commanded speed"
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Magnitude")

    plt.title(
        "Tracking Error vs Commanded Speed"
    )

    plt.grid(True)
    plt.legend()

    plt.tight_layout()

    plt.savefig(
        "error_vs_velocity_analysis.png",
        dpi=200
    )

    plt.close()

    # ============================================================
    # SAVE SUMMARY
    # ============================================================

    with open(
        "flight_analysis_summary.txt",
        "w"
    ) as f:

        f.write(
            "AUTONOMOUS FLIGHT PERFORMANCE ANALYSIS\n"
        )

        f.write("=" * 60 + "\n\n")

        f.write(
            f"Samples: {samples}\n"
        )

        f.write(
            f"Duration: {duration:.3f} s\n"
        )

        f.write(
            f"Mean error: {mean_error:.4f} m\n"
        )

        f.write(
            f"RMS error: {rms_error:.4f} m\n"
        )

        f.write(
            f"95th percentile error: {percentile_95:.4f} m\n"
        )

        f.write(
            f"Maximum error: {max_error:.4f} m\n"
        )

        f.write(
            f"Maximum error time: {max_error_time:.3f} s\n"
        )

        f.write(
            f"Within 0.25 m: {percent_25cm:.2f}%\n"
        )

        f.write(
            f"Within 0.50 m: {percent_50cm:.2f}%\n"
        )

        f.write(
            f"Within 1.00 m: {percent_1m:.2f}%\n"
        )

        f.write(
            f"Average commanded speed: "
            f"{avg_commanded_speed:.4f} m/s\n"
        )

        f.write(
            f"Maximum commanded speed: "
            f"{max_commanded_speed:.4f} m/s\n"
        )

        f.write(
            f"Desired trajectory distance: "
            f"{desired_distance:.4f} m\n"
        )

        f.write(
            f"Actual trajectory distance: "
            f"{actual_distance:.4f} m\n"
        )

    # ============================================================
    # FINISHED
    # ============================================================

    print()
    print("=" * 70)
    print("ANALYSIS COMPLETE")
    print("=" * 70)

    print()
    print("Generated files:")

    print("  trajectory_analysis.png")
    print("  tracking_error_analysis.png")
    print("  velocity_commands_analysis.png")
    print("  error_vs_velocity_analysis.png")
    print("  flight_analysis_summary.txt")

    print()
    print("No additional flight was performed.")
    print("Analysis was performed entirely from flight_log.csv.")
    print()


if __name__ == "__main__":
    main()
