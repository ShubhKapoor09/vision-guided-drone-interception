#!/usr/bin/env python3
"""
======================================================================
 LAYER 1 : PURSUIT / INTERCEPTION  (two drones)
======================================================================

WHAT THIS DOES
  Drone 1 (the TARGET) flies your existing figure-eight.
  Drone 2 (the PURSUER) chases and intercepts it using
  Proportional Navigation (PN), the same guidance law used in
  real interceptor missiles and pursuit UAVs.

HOW THE TWO DRONES ARE ADDRESSED (confirmed via `mavlink status`
on each PX4 instance's Onboard channel remote port)
  Drone 1 (target)  -> udpin://0.0.0.0:14541
  Drone 2 (pursuer) -> udpin://0.0.0.0:14542

======================================================================
 TWO BUGS FIXED IN THIS VERSION -- READ BEFORE RUNNING
======================================================================

BUG 1 : MAVSDK System() port collision (this was the real cause of
        both the range=0.00 and the frozen range=3.00 symptoms)

  System() with no port argument defaults to spawning its own
  internal mavsdk_server on port 50051. Creating a SECOND System()
  the same way collides with the first -- the two MAVSDK objects
  can end up silently reading the SAME underlying telemetry stream
  even though they are connected to two genuinely different PX4
  instances at the MAVLink level. That produces IDENTICAL tgt_state
  and pur_state values every tick, which is exactly what explains
  the original bug precisely:
      rel_n = rel_e = 0            ->  range = 0.00
      math.atan2(0, 0) = 0.0       ->  LOS   = 0 deg   (not an error)
  and why the constant-offset patch just froze that same duplicate
  stream at a fixed fake separation instead of fixing it.

  FIX: give each System() its own explicit, distinct port.

BUG 2 : raw local-NED subtraction across two vehicles is invalid

  Each PX4 instance sets its own local-NED origin at wherever IT
  armed. tgt_state.n/e and pur_state.n/e are each relative to a
  different, private zero point -- subtracting them directly (with
  or without a guessed constant offset) does not give a real-world
  separation. Manually guessing the Gazebo spawn offset is fragile
  and was, in fact, wrong here.

  FIX: use each vehicle's GLOBAL position (latitude/longitude,
  which IS a shared frame -- both vehicles reference the same
  Earth) and convert both to metres relative to one common
  reference point captured from the target's own initial position.
  This needs no assumptions about spawn poses at all. The target's
  own figure-eight tracking is untouched -- a single vehicle
  following its own local-NED path was never affected by this bug.

======================================================================
"""

import asyncio
import math
import time
import csv

from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityNedYaw


# ----------------------------------------------------------------------
# Target (figure-eight) parameters : unchanged from your validated
# single-vehicle project
# ----------------------------------------------------------------------
A = 3.0
B = 1.5
OMEGA = 0.45
TARGET_ALT = 3.0            # metres above launch (positive up)


# ----------------------------------------------------------------------
# Pursuer guidance parameters : unchanged, exactly as specified
# ----------------------------------------------------------------------
NAV_CONSTANT = 4.0          # PN navigation constant N
PURSUER_SPEED = 3.0         # m/s cruise speed of the pursuer
PURSUER_ALT = 3.0           # hold same altitude band as target
INTERCEPT_RADIUS = 0.8      # m, declare intercept within this distance
CONTROL_HZ = 20.0
DT = 1.0 / CONTROL_HZ
MISSION_TIMEOUT = 60.0      # s, safety stop if no intercept


# ----------------------------------------------------------------------
# Confirmed MAVSDK / PX4 MAVLink ports from `mavlink status`
# (Onboard channel remote port on each instance) -- unchanged, do
# not edit these again
# ----------------------------------------------------------------------
TARGET_ADDR = "udpin://0.0.0.0:14541"
PURSUER_ADDR = "udpin://0.0.0.0:14542"

# ----------------------------------------------------------------------
# BUG 1 FIX: distinct MAVSDK gRPC server ports, one per vehicle.
# These are unrelated to the MAVLink ports above -- this is purely
# the internal port each System() object's bundled mavsdk_server
# binds to. Any two free, distinct ports work.
# ----------------------------------------------------------------------
TARGET_MAVSDK_PORT = 50051
PURSUER_MAVSDK_PORT = 50052

# Earth radius used for the flat-earth lat/lon -> local metres
# conversion below. Accurate to well under a millimetre at the
# few-metre separations involved here.
R_EARTH = 6378137.0


def latlon_to_local(lat_deg, lon_deg, ref_lat_deg, ref_lon_deg):
    """Convert a (lat, lon) into local (north_m, east_m) relative to
    a shared reference point. This is BUG 2's fix: both vehicles'
    global positions share the same Earth, so this gives a common
    frame with no guessed offsets."""
    d_lat = math.radians(lat_deg - ref_lat_deg)
    d_lon = math.radians(lon_deg - ref_lon_deg)
    north = d_lat * R_EARTH
    east = d_lon * R_EARTH * math.cos(math.radians(ref_lat_deg))
    return north, east


# ======================================================================
# Shared live state for each vehicle, filled by TWO background tasks:
# one for local NED (used only for that vehicle's OWN control loop),
# one for global lat/lon (used only for the shared-frame pursuit
# geometry).
# ======================================================================
class VehicleState:
    def __init__(self):
        # local NED, relative to THIS vehicle's own private origin --
        # valid for that vehicle's own control loop only
        self.n = 0.0
        self.e = 0.0
        self.d = 0.0
        self.vn = 0.0
        self.ve = 0.0
        self.local_ready = False

        # global position -- a genuinely shared frame across vehicles
        self.lat = 0.0
        self.lon = 0.0
        self.global_ready = False

    @property
    def ready(self):
        return self.local_ready and self.global_ready


async def telemetry_loop_local(drone, state):
    """Own-vehicle local NED position + velocity."""
    async for pv in drone.telemetry.position_velocity_ned():
        state.n = pv.position.north_m
        state.e = pv.position.east_m
        state.d = pv.position.down_m
        state.vn = pv.velocity.north_m_s
        state.ve = pv.velocity.east_m_s
        state.local_ready = True


async def telemetry_loop_global(drone, state):
    """Global lat/lon -- the shared frame used for cross-vehicle
    pursuit geometry."""
    async for pos in drone.telemetry.position():
        state.lat = pos.latitude_deg
        state.lon = pos.longitude_deg
        state.global_ready = True


# ======================================================================
# Connection helper
# ======================================================================
async def connect(address, label, mavsdk_port):
    # BUG 1 FIX: explicit, distinct port per vehicle so the two
    # System() objects do not collide on the same default server.
    drone = System(port=mavsdk_port)

    print(f"[{label}] connecting on {address} (mavsdk port {mavsdk_port}) ...")

    await drone.connect(system_address=address)

    async for st in drone.core.connection_state():
        if st.is_connected:
            print(f"[{label}] connected")
            break

    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print(f"[{label}] position estimate OK")
            break

    return drone


async def arm_takeoff(drone, label, alt):
    await drone.action.arm()
    await drone.action.set_takeoff_altitude(alt)
    await drone.action.takeoff()

    print(f"[{label}] taking off to {alt} m")

    await asyncio.sleep(8)


async def start_offboard(drone, label):
    # PX4 rule: stream one setpoint BEFORE start()
    await drone.offboard.set_velocity_ned(
        VelocityNedYaw(0, 0, 0, 0)
    )

    try:
        await drone.offboard.start()
        print(f"[{label}] offboard started")

    except OffboardError as e:
        print(f"[{label}] offboard start failed: {e._result.result}")
        await drone.action.land()
        raise


# ======================================================================
# TARGET behaviour : fly the figure-eight
#
# Unchanged in substance from your validated single-vehicle project --
# this uses the target's OWN local NED telemetry, which was never
# affected by either bug (a single vehicle tracking its own local
# path is self-consistent regardless of a second vehicle's origin).
# ======================================================================
async def fly_target(drone, state):
    # Capture home after a short settle
    await asyncio.sleep(1)

    home_n, home_e = state.n, state.e
    hold_down = state.d

    t0 = time.monotonic()

    while True:
        t = time.monotonic() - t0

        tgt_n = home_n + A * math.sin(OMEGA * t)
        tgt_e = home_e + B * math.sin(2 * OMEGA * t)

        # Feedforward velocity of the path
        ff_n = A * OMEGA * math.cos(OMEGA * t)
        ff_e = 2 * B * OMEGA * math.cos(2 * OMEGA * t)

        # Light P correction to stay on the path
        cmd_n = ff_n + 1.0 * (tgt_n - state.n)
        cmd_e = ff_e + 1.0 * (tgt_e - state.e)
        cmd_d = 0.8 * (hold_down - state.d)

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(cmd_n, cmd_e, cmd_d, 0.0)
        )

        await asyncio.sleep(DT)


# ======================================================================
# PURSUER behaviour : Proportional Navigation intercept
#
# The guidance LAW is unchanged. What changed is where rel_n/rel_e
# come from: previously raw (and, due to Bug 1, duplicated) local
# NED; now the shared lat/lon-derived frame (Bug 2 fix), evaluated
# fresh every tick from live telemetry -- no assumed offsets.
# ======================================================================
async def fly_pursuer(pursuer, tgt_state, pur_state, ref_lat, ref_lon, logfile):
    hold_down = pur_state.d
    prev_los = None
    t0 = time.monotonic()

    log = csv.writer(logfile)

    log.writerow([
        "t",
        "range_m",
        "los_deg",
        "los_rate",
        "cmd_vn",
        "cmd_ve",
        "pur_n",   # common-frame north (from lat/lon), not raw local
        "pur_e",   # common-frame east  (from lat/lon), not raw local
        "tgt_n",
        "tgt_e"
    ])

    while True:
        t = time.monotonic() - t0

        # --------------------------------------------------------------
        # BUG 2 FIX: convert BOTH vehicles' live global position into
        # the same local tangent plane, anchored at ref_lat/ref_lon
        # (captured once, from the target's own initial position, in
        # main()). This is the "common reference from initial
        # telemetry" -- no guessed spawn offsets anywhere.
        # --------------------------------------------------------------
        tgt_n, tgt_e = latlon_to_local(tgt_state.lat, tgt_state.lon, ref_lat, ref_lon)
        pur_n, pur_e = latlon_to_local(pur_state.lat, pur_state.lon, ref_lat, ref_lon)

        rel_n = tgt_n - pur_n
        rel_e = tgt_e - pur_e

        rng = math.hypot(rel_n, rel_e)

        # --------------------------------------------------------------
        # Line-of-sight angle (atan2 in the NE plane)
        # --------------------------------------------------------------
        los = math.atan2(rel_e, rel_n)

        # --------------------------------------------------------------
        # LOS rotation rate
        # Finite difference, wrapped to [-pi, pi]
        # --------------------------------------------------------------
        if prev_los is None:
            los_rate = 0.0

        else:
            dlos = los - prev_los
            dlos = (dlos + math.pi) % (2 * math.pi) - math.pi
            los_rate = dlos / DT

        prev_los = los

        # --------------------------------------------------------------
        # Proportional Navigation, velocity form -- UNCHANGED law
        # Base heading: straight at the target
        # PN lead: rotate commanded heading proportional to LOS rate
        # --------------------------------------------------------------
        base_heading = los

        lead = NAV_CONSTANT * los_rate * DT

        cmd_heading = base_heading + lead

        cmd_vn = PURSUER_SPEED * math.cos(cmd_heading)
        cmd_ve = PURSUER_SPEED * math.sin(cmd_heading)

        # Hold altitude -- own local telemetry, per-vehicle, unaffected
        # by either bug
        cmd_vd = 0.8 * (hold_down - pur_state.d)

        await pursuer.offboard.set_velocity_ned(
            VelocityNedYaw(cmd_vn, cmd_ve, cmd_vd, 0.0)
        )

        log.writerow([
            f"{t:.2f}",
            f"{rng:.3f}",
            f"{math.degrees(los):.1f}",
            f"{los_rate:.4f}",
            f"{cmd_vn:.3f}",
            f"{cmd_ve:.3f}",
            f"{pur_n:.3f}",
            f"{pur_e:.3f}",
            f"{tgt_n:.3f}",
            f"{tgt_e:.3f}"
        ])

        if t % 1.0 < DT:
            print(
                f"t={t:5.1f}s  "
                f"range={rng:5.2f} m  "
                f"LOS={math.degrees(los):6.1f} deg  "
                f"rate={los_rate:+.3f}"
            )

        # --------------------------------------------------------------
        # Intercept condition
        # --------------------------------------------------------------
        if rng < INTERCEPT_RADIUS:
            print(
                f"\n*** INTERCEPT at t={t:.1f}s, "
                f"range={rng:.2f} m ***"
            )
            return True

        if t > MISSION_TIMEOUT:
            print(
                f"\n[timeout] no intercept within "
                f"{MISSION_TIMEOUT}s"
            )
            return False

        await asyncio.sleep(DT)


# ======================================================================
# MAIN
# ======================================================================
async def main():
    # Connect both vehicles -- BUG 1 FIX: distinct mavsdk_server ports
    target = await connect(TARGET_ADDR, "TARGET", TARGET_MAVSDK_PORT)
    pursuer = await connect(PURSUER_ADDR, "PURSUER", PURSUER_MAVSDK_PORT)

    # Shared telemetry states (local NED + global lat/lon each)
    tgt_state = VehicleState()
    pur_state = VehicleState()

    asyncio.ensure_future(telemetry_loop_local(target, tgt_state))
    asyncio.ensure_future(telemetry_loop_global(target, tgt_state))
    asyncio.ensure_future(telemetry_loop_local(pursuer, pur_state))
    asyncio.ensure_future(telemetry_loop_global(pursuer, pur_state))

    # Wait until BOTH local and global telemetry are flowing for
    # both vehicles
    while not (tgt_state.ready and pur_state.ready):
        await asyncio.sleep(0.1)

    # BUG 2 FIX: capture the shared reference point ONCE, from the
    # target's own initial global position. Both vehicles are
    # converted relative to this same point every tick in
    # fly_pursuer(); this is the "common reference from initial
    # telemetry" with no assumed spawn offsets.
    ref_lat, ref_lon = tgt_state.lat, tgt_state.lon
    print(f"[REF] shared frame anchored at lat={ref_lat:.7f} lon={ref_lon:.7f}")

    # Takeoff
    await arm_takeoff(target, "TARGET", TARGET_ALT)
    await arm_takeoff(pursuer, "PURSUER", PURSUER_ALT)

    # Start Offboard
    await start_offboard(target, "TARGET")
    await start_offboard(pursuer, "PURSUER")

    # Run target's figure-eight as a background task
    target_task = asyncio.ensure_future(fly_target(target, tgt_state))

    # Give target a head start
    await asyncio.sleep(3)

    # Log pursuit
    with open("pursuit_log.csv", "w", newline="") as f:
        intercepted = await fly_pursuer(
            pursuer, tgt_state, pur_state, ref_lat, ref_lon, f
        )

    # Clean shutdown
    target_task.cancel()

    for d, lbl in ((target, "TARGET"), (pursuer, "PURSUER")):
        try:
            await d.offboard.stop()
        except OffboardError:
            pass

        await d.action.land()

    print(
        "both drones landing;",
        "intercept achieved" if intercepted else "no intercept"
    )


if __name__ == "__main__":
    asyncio.run(main())
