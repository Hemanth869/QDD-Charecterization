#!/usr/bin/env python3
"""stepped_10deg_sweep.py — 10° Stepped Sweep across the envelope without file logging.

Runs the actuator through discrete 10° waypoints (e.g. 0° -> 360° or 0° -> 180°),
holding at each waypoint, with zero log files written to disk.
Live telemetry is displayed directly in stdout.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
import time
from typing import Optional, Tuple

_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_ROOT / "actuator_sdk_share" / "sdk" / "python" / "src"))

from actuator_sdk import Actuator, Bus, load_motor_types
from actuator_sdk.protocol.codec import MitCodec
from actuator_sdk.transport import open_transport

load_motor_types()

_DEG2RAD = math.pi / 180.0
_RAD2DEG = 180.0 / math.pi
_HOME_FILE = _ROOT / "actuator_sdk_share" / "applications" / "motor_home.json"


def load_home_offset(can_id: int) -> float:
    if not _HOME_FILE.exists():
        return 0.0
    try:
        return json.loads(_HOME_FILE.read_text()).get(str(can_id), 0.0)
    except Exception:
        return 0.0


def smooth_ramp(start: float, target: float, speed: float, elapsed: float) -> Tuple[float, Optional[float]]:
    span = target - start
    travel = abs(span) / speed if speed > 0 else 0.0
    if travel <= 0.0 or elapsed >= travel:
        return target, 0.0
    phase = math.pi * elapsed / travel
    pos = start + span * 0.5 * (1.0 - math.cos(phase))
    vel = span * math.pi / (2.0 * travel) * math.sin(phase)
    return pos, vel


def run_stepped_sweep(
    can_iface: str = "fdb0",
    can_id: int = 5,
    motor_type: str = "delta",
    kp: float = 120.0,
    kd: float = 4.80,
    tff_peak: float = 3.0,
    feedforward_mode: str = "sine",  # 'sine' or 'fixed'
    max_angle: float = 360.0,
    step_deg: float = 10.0,
    hold_sec: float = 1.5,
    speed_dps: float = 20.0,
    bidirectional: bool = False,
    rate_hz: float = 50.0,
) -> None:
    print("=" * 68)
    print("       ACTUATOR 10° STEPPED TRAJECTORY SWEEP (NO LOGS)          ")
    print("=" * 68)
    print(f"CAN Node ID        : {can_id} on {can_iface} ({motor_type})")
    print(f"Gains              : Kp = {kp:.1f} N·m/rad, Kd = {kd:.2f} N·m·s/rad")
    print(f"Feedforward Mode   : {feedforward_mode.upper()} (Peak = {tff_peak:.2f} N·m)")
    print(f"Trajectory         : 0.0° -> {max_angle:.1f}° in +{step_deg:.1f}° steps")
    print(f"Hold per Waypoint  : {hold_sec:.1f} s | Speed: {speed_dps:.1f}°/s")
    print(f"Bidirectional      : {'YES (Return 360° -> 0°)' if bidirectional else 'NO (Direct return to 0°)'}")
    print(f"Disk Logging       : DISABLED (Strict No-Log Mode)")
    print("=" * 68 + "\n")

    transport = open_transport(can_iface, bitrate=1_000_000)
    bus = Bus(transport)
    home_offset = load_home_offset(can_id)
    print(f"[INIT] Loaded home zero offset for ID {can_id}: {home_offset:+.2f}°")

    motor = Actuator(
        id=can_id,
        motor_type=motor_type,
        bus=bus,
        codec=MitCodec(),
        zero_offset=home_offset,
        jump_margin=None,
    )
    motor._reply_timeout = 0.050

    def compute_tff(target_or_current_angle: float) -> float:
        if feedforward_mode == "sine":
            return tff_peak * math.sin(target_or_current_angle * _DEG2RAD)
        else:
            # Fixed step feedforward (+3.0 in [0, 180], -3.0 in (180, 360])
            norm_deg = target_or_current_angle % 360.0
            if norm_deg <= 180.0:
                return tff_peak
            else:
                return -tff_peak

    try:
        motor.enable()
        time.sleep(1.250)
        t_deadline = time.monotonic() + 1.0
        motor._reply_timeout = 0.100
        st = motor.refresh()
        while st.faulted and time.monotonic() < t_deadline:
            time.sleep(0.020)
            st = motor.refresh()
        motor._reply_timeout = 0.050

        if st.faulted:
            raise RuntimeError(f"Motor {can_id} failed to initialize: {st.fault.value}")

        current_angle = st.angle
        print(f"[INIT] Motor enabled successfully. Current angle: {current_angle:+.2f}°")

        dt = 1.0 / rate_hz

        # Center to 0.0° if not already there
        if abs(current_angle) > 1.0:
            print(f"[INIT] Centering to 0.0° before sweep starting...")
            t0 = time.monotonic()
            travel = abs(current_angle) / speed_dps
            while time.monotonic() - t0 < travel + 1.0:
                elapsed = time.monotonic() - t0
                p_goal, v_goal = smooth_ramp(current_angle, 0.0, speed_dps, elapsed)
                t_ff = compute_tff(p_goal)
                motor.set_command(p=p_goal, v=v_goal or 0.0, kp=kp * _DEG2RAD, kd=kd * _DEG2RAD, t_ff=t_ff)
                time.sleep(dt)
            time.sleep(0.5)

        # Build waypoints list
        steps_forward = int(round(max_angle / step_deg))
        waypoints = [round(i * step_deg, 1) for i in range(1, steps_forward + 1)]
        if bidirectional:
            waypoints += [round(i * step_deg, 1) for i in range(steps_forward - 1, -1, -1)]

        print(f"\n[SWEEP] Starting sweep across {len(waypoints)} waypoints...")
        print(f"{'Step':>4} | {'Target':>8} | {'Measured':>9} | {'Error':>7} | {'Torque':>9} | {'Status':>8}")
        print("-" * 55)

        prev_angle = 0.0
        for idx, target_angle in enumerate(waypoints, start=1):
            # 1. Smooth transit to waypoint
            t_transit_start = time.monotonic()
            travel_time = abs(target_angle - prev_angle) / speed_dps
            while time.monotonic() - t_transit_start < travel_time:
                elapsed = time.monotonic() - t_transit_start
                p_goal, v_goal = smooth_ramp(prev_angle, target_angle, speed_dps, elapsed)
                t_ff = compute_tff(p_goal)
                motor.set_command(p=p_goal, v=v_goal or 0.0, kp=kp * _DEG2RAD, kd=kd * _DEG2RAD, t_ff=t_ff)
                time.sleep(dt)

            # 2. Hold phase at waypoint
            t_hold_start = time.monotonic()
            measured_angles = []
            measured_torques = []
            while time.monotonic() - t_hold_start < hold_sec:
                t_ff = compute_tff(target_angle)
                st = motor.set_command(p=target_angle, v=0.0, kp=kp * _DEG2RAD, kd=kd * _DEG2RAD, t_ff=t_ff)
                measured_angles.append(st.angle)
                measured_torques.append(st.torque)
                time.sleep(dt)

            # Compute stats for display
            tail_len = max(1, int(len(measured_angles) * 0.5))
            settled_pos = sum(measured_angles[-tail_len:]) / float(tail_len)
            settled_tau = sum(measured_torques[-tail_len:]) / float(tail_len)
            error = settled_pos - target_angle
            status = "OK" if abs(error) <= 1.50 else "WARN"

            print(f"{idx:>4} | {target_angle:>7.1f}° | {settled_pos:>8.2f}° | {error:>+6.2f}° | {settled_tau:>+7.2f} Nm | {status:>8}")
            prev_angle = target_angle

        # If not bidirectional, return smoothly to 0.0°
        if not bidirectional and prev_angle != 0.0:
            print("\n[COOLING] Returning smoothly to 0.0° hang equilibrium...")
            t_down = time.monotonic()
            travel_down = abs(prev_angle) / speed_dps
            while time.monotonic() - t_down < travel_down + 1.0:
                elapsed = time.monotonic() - t_down
                p_goal, v_goal = smooth_ramp(prev_angle, 0.0, speed_dps, elapsed)
                t_ff = compute_tff(p_goal)
                motor.set_command(p=p_goal, v=v_goal or 0.0, kp=kp * _DEG2RAD, kd=kd * _DEG2RAD, t_ff=t_ff)
                time.sleep(dt)

        # Settle at zero
        t_rest = time.monotonic()
        while time.monotonic() - t_rest < 2.0:
            motor.set_command(p=0.0, v=0.0, kp=20.0 * _DEG2RAD, kd=1.5 * _DEG2RAD, t_ff=0.0)
            time.sleep(dt)

        print("\n[COMPLETE] 10° stepped sweep finished successfully. Actuator parked at 0.0°.")

    except KeyboardInterrupt:
        print("\n[STOP] User interrupted sweep via Ctrl-C.")
    finally:
        print("[SHUTDOWN] Relaxing and disabling actuator.")
        motor.relax()
        motor.disable()
        transport.close()


def main() -> None:
    ap = argparse.ArgumentParser(description="Actuator 10° Stepped Sweep (No Disk Logs)")
    ap.add_argument("--can", default="fdb0", help="CAN interface (default: fdb0)")
    ap.add_argument("--id", type=int, default=5, help="CAN node ID (default: 5)")
    ap.add_argument("--motor", default="delta", help="Motor profile")
    ap.add_argument("--kp", type=float, default=120.0, help="Kp gain (N·m/rad)")
    ap.add_argument("--kd", type=float, default=4.80, help="Kd gain (N·m·s/rad)")
    ap.add_argument("--tff", type=float, default=3.0, help="Gravity feedforward peak (N·m)")
    ap.add_argument("--feedforward", choices=["sine", "fixed"], default="sine", help="Feedforward mode")
    ap.add_argument("--max-angle", type=float, default=360.0, help="Max angle in degrees (default: 360.0)")
    ap.add_argument("--step", type=float, default=10.0, help="Step increment in degrees (default: 10.0)")
    ap.add_argument("--hold", type=float, default=1.5, help="Hold duration per step in seconds (default: 1.5)")
    ap.add_argument("--speed", type=float, default=20.0, help="Transit speed in deg/s (default: 20.0)")
    ap.add_argument("--bidirectional", action="store_true", help="Traverse forward then backward back to 0°")
    args = ap.parse_args()

    run_stepped_sweep(
        can_iface=args.can,
        can_id=args.id,
        motor_type=args.motor,
        kp=args.kp,
        kd=args.kd,
        tff_peak=args.tff,
        feedforward_mode=args.feedforward,
        max_angle=args.max_angle,
        step_deg=args.step,
        hold_sec=args.hold,
        speed_dps=args.speed,
        bidirectional=args.bidirectional,
    )


if __name__ == "__main__":
    main()
