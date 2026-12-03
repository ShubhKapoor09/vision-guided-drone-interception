#!/usr/bin/env python3
"""
07_autonomous_controller.py -- Autonomous figure-eight tracking via
feedforward + feedback (PD) velocity control.

============================================================================
WHY THIS VERSION IS DIFFERENT FROM A PLAIN PID-ON-ERROR CONTROLLER
============================================================================
A controller that only computes  v_command = PID(target - actual)  is a
REGULATOR: it's designed to hold a system at a fixed setpoint and reject
disturbances. It has no way to "know" the target is moving except by
lagging behind it -- and that lag is worst exactly at the high-curvature
turning points of a figure-eight, because that's where the target's
direction changes fastest.

Since we already have the trajectory as a closed-form equation, we can
compute its exact instantaneous velocity analytically (a "feedforward"
term) and add that directly to the command:

    v_command = v_feedforward(t) + Kp * position_error + Kd * d(error)/dt

The feedforward term does the actual work of matching the target's motion.
Kp/Kd now only have to correct small RESIDUAL errors (sensor noise, minor
model mismatch) -- a much easier, better-conditioned control problem than
asking pure feedback to discover and match a moving target from scratch.
This is the same feedforward+feedback cascade structure PX4's own internal
multicopter position controller uses.

Integral action (Ki) is deliberately small/off by default: integral terms
are meant to correct steady-state bias from constant disturbances (e.g.
wind), not to chase a moving reference -- using a large Ki against a moving
target is what caused the windup/overshoot in the earlier version (see the
t=16.5s point in the original log, where actual position went OUTSIDE the
entire trajectory's envelope -- a classic windup signature).

============================================================================
SECOND FIX: TELEMETRY POLLING PATTERN
============================================================================
The previous get_position() did:
    async for pv in drone.telemetry.position_velocity_ned(): return pv...
called fresh every control-loop iteration. That blocks each iteration until
the NEXT telemetry message arrives, adding non-deterministic per-iteration
delay on top of an already lag-sensitive tracking problem. Here, a single
background task subscribes ONCE and continuously updates a shared state
object; the control loop reads the latest value at its own fixed rate,
decoupling telemetry ingestion rate from control loop rate.
"""

import asyncio
import csv
import math
import time

from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityNedYaw

# ============================================================
# CONTROLLER PARAMETERS
# ============================================================
# Feedforward now does the heavy lifting of matching the trajectory's
# motion, so Kp/Kd only need to correct small residual errors -- that's
# why these gains are modest compared to a pure-PID approach.
KP = 1.0            # corrects residual position error
KI = 0.0             # off by default -- see note above; safe to raise
                     # slightly (e.g. 0.05) ONLY if you observe a small
                     # steady-state bias, not to fix tracking lag
KD = 0.15            # damps the residual error's rate of change
KP_ALT = 0.8         # simple P controller to hold altitude constant

INTEGRAL_LIMIT = 1.0     # anti-windup clamp on the integral accumulator
MAX_VELOCITY = 3.0       # m/s, safety cap on commanded horizontal speed
SAFETY_ABORT_ERROR = 2.5 # m, if tracking error exceeds this, land now.
                          # With feedforward in place, normal residual
                          # error should stay well under 1 m, so this
                          # should rarely trigger -- it's a genuine
                          # safety net, not a normal-operation tripwire.

TAKEOFF_ALTITUDE = 3.0   # m
STABILIZE_SECONDS = 2.0  # hover pause after takeoff before tracking starts
CONTROL_RATE_HZ = 20.0   # control loop update rate
CONTROL_DT = 1.0 / CONTROL_RATE_HZ

# Figure-eight dimensions (unchanged from your original)
A = 3.0
B = 1.5
OMEGA = 0.45
# The full figure-eight closes after exactly one period of the (slower)
# north oscillation -- computed, not guessed, so it stays correct even if
# you change OMEGA later.
TRAJECTORY_DURATION = 2.0 * math.pi / OMEGA


# ============================================================
# SHARED TELEMETRY STATE (updated by a background task)
# ============================================================
class TelemetryState:
    def __init__(self):
        self.north = 0.0
        self.east = 0.0
        self.down = 0.0
        self.have_fix = False


async def telemetry_task(drone: System, state: TelemetryState):
    """Subscribes ONCE, runs for the life of the program, and keeps
    `state` updated with the latest NED position. The control loop below
    just reads `state.north/east/down` -- it never waits on telemetry."""
    async for pv in drone.telemetry.position_velocity_ned():
        state.north = pv.position.north_m
        state.east = pv.position.east_m
        state.down = pv.position.down_m
        state.have_fix = True


# ============================================================
# TRAJECTORY: position AND its analytic derivative (feedforward velocity)
# ============================================================
def trajectory_position(t, home_n, home_e):
    """Desired NED (north, east) at time t, relative to the captured
    home position -- NOT a fixed absolute origin."""
    n = home_n + A * math.sin(OMEGA * t)
    e = home_e + B * math.sin(2.0 * OMEGA * t)
    return n, e


def trajectory_velocity_feedforward(t):
    """Analytic d/dt of trajectory_position -- this is the whole point.
    We KNOW the trajectory equation, so we don't need to estimate its
    velocity from noisy position samples; we compute it exactly."""
    vn = A * OMEGA * math.cos(OMEGA * t)
    ve = 2.0 * B * OMEGA * math.cos(2.0 * OMEGA * t)
    return vn, ve


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


# ============================================================
# MAIN
# ============================================================
async def run():
    print("=" * 40)
    print(" AUTONOMOUS FIGURE-EIGHT CONTROLLER")
    print(" (feedforward + PD feedback)")
    print("=" * 40)

    drone = System()
    print("\nConnecting to PX4 SITL...")
    await drone.connect(system_address="udpin://0.0.0.0:14540")

    print("Waiting for connection...")
    async for state_conn in drone.core.connection_state():
        if state_conn.is_connected:
            print("\u2713 Drone connected")
            break

    print("Waiting for position estimate...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("\u2713 Position estimate OK")
            break

    # Start the background telemetry task -- runs for the whole program.
    state = TelemetryState()
    telem_task = asyncio.ensure_future(telemetry_task(drone, state))
    while not state.have_fix:
        await asyncio.sleep(0.05)

    print(f"\nInitial position: North={state.north:.2f}  East={state.east:.2f}  Down={state.down:.2f}")

    # Open the flight log up front so it captures everything, including
    # an aborted flight.
    log_file = open("flight_log.csv", "w", newline="")
    logger = csv.writer(log_file)
    logger.writerow([
        "t", "target_n", "target_e", "actual_n", "actual_e",
        "error_m", "cmd_vn", "cmd_ve", "cmd_vd",
        "target_down", "actual_d", "error_down",
    ])

    landed_cleanly = False
    try:
        print("\nArming...")
        await drone.action.arm()
        print("\u2713 Armed")

        print("Taking off...")
        await drone.action.set_takeoff_altitude(TAKEOFF_ALTITUDE)
        await drone.action.takeoff()
        await asyncio.sleep(8)  # let it physically reach altitude
        print("\u2713 Takeoff complete")

        # --- The one rule of Offboard: stream a setpoint BEFORE start() ---
        print("Priming Offboard with an initial hold setpoint...")
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, 0.0))
        try:
            await drone.offboard.start()
        except OffboardError as error:
            print(f"Offboard start failed: {error._result.result}")
            await drone.action.land()
            return
        print("\u2713 Offboard control started")

        # Stabilize: hold position briefly so the tracking loop starts
        # from a settled state, not mid-transient from takeoff.
        print(f"Stabilizing for {STABILIZE_SECONDS:.0f}s...")
        stabilize_end = time.monotonic() + STABILIZE_SECONDS
        while time.monotonic() < stabilize_end:
            await drone.offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, 0.0))
            await asyncio.sleep(CONTROL_DT)

        # Capture home position AFTER stabilizing -- the trajectory is
        # defined relative to where the drone actually is now, not a
        # theoretical (0,0).
        home_n, home_e = state.north, state.east
        target_down = state.down  # hold this altitude for the whole flight
        print(f"Home position captured: North={home_n:.2f}  East={home_e:.2f}")

        print("\n" + "=" * 40)
        print(" TRACKING FIGURE-EIGHT")
        print("=" * 40)

        integral_n = 0.0
        integral_e = 0.0
        prev_error_n = 0.0
        prev_error_e = 0.0

        t = 0.0
        loop_start = time.monotonic()
        next_print = 0.0

        while t < TRAJECTORY_DURATION:
            target_n, target_e = trajectory_position(t, home_n, home_e)
            ff_vn, ff_ve = trajectory_velocity_feedforward(t)

            actual_n, actual_e, actual_d = state.north, state.east, state.down

            error_n = target_n - actual_n
            error_e = target_e - actual_e
            error_mag = math.hypot(error_n, error_e)

            # Integral, with anti-windup clamp.
            integral_n = clamp(integral_n + error_n * CONTROL_DT, -INTEGRAL_LIMIT, INTEGRAL_LIMIT)
            integral_e = clamp(integral_e + error_e * CONTROL_DT, -INTEGRAL_LIMIT, INTEGRAL_LIMIT)

            # Derivative of the ERROR (not of raw position), to avoid
            # "derivative kick" from a step in the target.
            deriv_n = (error_n - prev_error_n) / CONTROL_DT
            deriv_e = (error_e - prev_error_e) / CONTROL_DT
            prev_error_n, prev_error_e = error_n, error_e

            # THE key line: feedforward + feedback, not feedback alone.
            cmd_vn = ff_vn + KP * error_n + KI * integral_n + KD * deriv_n
            cmd_ve = ff_ve + KP * error_e + KI * integral_e + KD * deriv_e

            # Simple altitude hold.
            #
            # BUGFIX: this previously read `cmd_vd = -KP_ALT * error_down`.
            # error_down is already computed as (target - actual), the same
            # convention used correctly for north/east above -- positive
            # error_down means the target is less negative than actual,
            # i.e. the drone is TOO HIGH and needs to descend (positive
            # cmd_vd in NED). The old extra minus sign inverted this into
            # positive feedback: every correction pushed further from the
            # target instead of toward it, which is exactly what produced
            # the unbounded cmd_vd drift (-> -19.7 m/s) in the original log.
            # No sign flip is needed here, for the same reason none is
            # needed for cmd_vn/cmd_ve above.
            error_down = target_down - actual_d
            cmd_vd = KP_ALT * error_down

            # Saturate horizontal speed (should rarely engage now).
            speed = math.hypot(cmd_vn, cmd_ve)
            if speed > MAX_VELOCITY:
                scale = MAX_VELOCITY / speed
                cmd_vn *= scale
                cmd_ve *= scale

            await drone.offboard.set_velocity_ned(VelocityNedYaw(cmd_vn, cmd_ve, cmd_vd, 0.0))

            logger.writerow([
                f"{t:.2f}", f"{target_n:.3f}", f"{target_e:.3f}",
                f"{actual_n:.3f}", f"{actual_e:.3f}", f"{error_mag:.3f}",
                f"{cmd_vn:.3f}", f"{cmd_ve:.3f}", f"{cmd_vd:.3f}",
                f"{target_down:.3f}", f"{actual_d:.3f}", f"{error_down:.3f}",
            ])

            if t >= next_print:
                print(f"t={t:5.1f}s | target=({target_n:+.2f},{target_e:+.2f}) "
                      f"| actual=({actual_n:+.2f},{actual_e:+.2f}) | error={error_mag:.2f}m")
                next_print += 1.0

            if error_mag > SAFETY_ABORT_ERROR:
                print(f"\n!!! SAFETY ABORT !!!\nTracking error = {error_mag:.2f} m")
                break

            await asyncio.sleep(CONTROL_DT)
            t = time.monotonic() - loop_start  # real elapsed time, not
                                                # an assumed fixed step

        else:
            print("\n\u2713 Trajectory complete")
            landed_cleanly = True

        print("\nStopping Offboard...")
        try:
            await drone.offboard.stop()
        except OffboardError as error:
            print(f"Offboard stop failed: {error._result.result}")

    finally:
        log_file.close()
        print("\u2713 Flight log saved to flight_log.csv")
        print("Landing...")
        await drone.action.land()
        async for in_air in drone.telemetry.in_air():
            if not in_air:
                break
        print("\u2713 Flight complete" + (" (full trajectory)" if landed_cleanly else " (aborted early)"))
        telem_task.cancel()


if __name__ == "__main__":
    asyncio.run(run())
