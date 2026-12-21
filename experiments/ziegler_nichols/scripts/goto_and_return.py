#!/usr/bin/env python3
"""goto_and_return.py — Single continuous session to move to target angle, hold, and slowly return to zero.

Prevents QDD gravity drop by keeping the actuator energized throughout the entire sequence.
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


def execute_motion(
    target_deg: float = 120.0,
    kp: float = 110.0,
    kd: float = 4.80,
    tff_peak: float = 3.00,
    hold_sec: float = 4.0,
    speed_up: float = 20.0,
    speed_down: float = 15.0,
    can_iface: str = "fdb0",
    can_id: int = 5,
    motor_type: str = "delta",
    rate_hz: float = 50.0,
) -> None:
    print("=" * 65)
    print("      CONTINUOUS MOTION: GOTO TARGET -> HOLD -> RETURN TO ZERO    ")
    print("=" * 65)
    print(f"CAN Node ID   : {can_id} on {can_iface} ({motor_type})")
    print(f"Target Angle  : {target_deg:+.1f}°")
    print(f"Gains         : Kp = {kp:.1f} N·m/rad, Kd = {kd:.2f} N·m·s/rad")
    print(f"Hold Time     : {hold_sec:.1f} seconds")
    print(f"Speeds        : Up = {speed_up:.1f}°/s, Down = {speed_down:.1f}°/s (Slow return)")
    print("=" * 65 + "\n")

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

        start_angle = st.angle
        print(f"[INIT] Motor enabled. Starting position: {start_angle:+.2f}°")

        dt = 1.0 / rate_hz

        # PHASE 1: Smooth S-curve ramp from starting angle to target_deg
        print(f"\n[PHASE 1] Moving smoothly to {target_deg:+.1f}° at {speed_up:.1f}°/s...")
        t_up = time.monotonic()
        travel_up = abs(target_deg - start_angle) / speed_up
        while time.monotonic() - t_up < travel_up + 0.5:
            elapsed = time.monotonic() - t_up
            p_goal, v_goal = smooth_ramp(start_angle, target_deg, speed_up, elapsed)
            t_ff = tff_peak * math.sin(p_goal * _DEG2RAD)
            st = motor.set_command(
                p=p_goal,
                v=v_goal or 0.0,
                kp=kp * _DEG2RAD,
                kd=kd * _DEG2RAD,
                t_ff=t_ff,
            )
            print(f"\r  Moving: pos = {st.angle:+7.2f}° | vel = {st.speed:+6.1f}°/s | torque = {st.torque:+5.2f} N·m", end="", flush=True)
            time.sleep(dt)

        print()

        # PHASE 2: Hold at target_deg
        print(f"\n[PHASE 2] Holding at {target_deg:+.1f}° for {hold_sec:.1f} seconds...")
        t_hold = time.monotonic()
        while time.monotonic() - t_hold < hold_sec:
            t_ff = tff_peak * math.sin(target_deg * _DEG2RAD)
            st = motor.set_command(
                p=target_deg,
                v=0.0,
                kp=kp * _DEG2RAD,
                kd=kd * _DEG2RAD,
                t_ff=t_ff,
            )
            remaining = hold_sec - (time.monotonic() - t_hold)
            print(f"\r  Holding: pos = {st.angle:+7.2f}° (err = {st.angle - target_deg:+5.2f}°) | torque = {st.torque:+5.2f} N·m | remaining = {remaining:4.1f}s", end="", flush=True)
            time.sleep(dt)

        print()

        # PHASE 3: Smooth slow return to 0.0°
        st_end = motor.refresh()
        current_deg = st_end.angle
        print(f"\n[PHASE 3] Slowly returning from {current_deg:+.1f}° to 0.0° at {speed_down:.1f}°/s...")
        t_down = time.monotonic()
        travel_down = abs(current_deg) / speed_down
        while time.monotonic() - t_down < travel_down + 0.8:
            elapsed = time.monotonic() - t_down
            p_goal, v_goal = smooth_ramp(current_deg, 0.0, speed_down, elapsed)
            t_ff = tff_peak * math.sin(p_goal * _DEG2RAD)
            st = motor.set_command(
                p=p_goal,
                v=v_goal or 0.0,
                kp=kp * _DEG2RAD,
                kd=kd * _DEG2RAD,
                t_ff=t_ff,
            )
            print(f"\r  Returning: pos = {st.angle:+7.2f}° | vel = {st.speed:+6.1f}°/s | torque = {st.torque:+5.2f} N·m", end="", flush=True)
            time.sleep(dt)

        print()

        # PHASE 4: Settle at 0.0° with soft compliance
        print("\n[PHASE 4] Settling at 0.0° hang equilibrium for 2.0 seconds...")
        t_rest = time.monotonic()
        while time.monotonic() - t_rest < 2.0:
            st = motor.set_command(
                p=0.0,
                v=0.0,
                kp=20.0 * _DEG2RAD,
                kd=1.5 * _DEG2RAD,
                t_ff=0.0,
            )
            print(f"\r  Settling: pos = {st.angle:+7.2f}° | torque = {st.torque:+5.2f} N·m", end="", flush=True)
            time.sleep(dt)

        print("\n\n[SUCCESS] Trajectory complete. Arm safely parked at 0.0°.")

    except KeyboardInterrupt:
        print("\n\n[ABORT] User interrupted motion via Ctrl-C.")
    finally:
        print("[SHUTDOWN] Relaxing and disabling actuator.")
        motor.relax()
        motor.disable()
        transport.close()
        print("[DONE] Actuator safely relaxed and transport closed.")


def main() -> None:
    ap = argparse.ArgumentParser(description="Go to target angle and slowly return to zero")
    ap.add_argument("--target", type=float, default=120.0, help="Target angle (deg)")
    ap.add_argument("--kp", type=float, default=110.0, help="Kp gain (N·m/rad)")
    ap.add_argument("--kd", type=float, default=4.80, help="Kd gain (N·m·s/rad)")
    ap.add_argument("--tff", type=float, default=3.00, help="Gravity feedforward peak (N·m)")
    ap.add_argument("--hold", type=float, default=4.0, help="Hold duration at target (sec)")
    ap.add_argument("--speed-up", type=float, default=20.0, help="Speed to target (deg/s)")
    ap.add_argument("--speed-down", type=float, default=15.0, help="Speed returning to 0 (deg/s)")
    ap.add_argument("--can", default="fdb0", help="CAN interface")
    ap.add_argument("--id", type=int, default=5, help="CAN node ID")
    args = ap.parse_args()

    execute_motion(
        target_deg=args.target,
        kp=args.kp,
        kd=args.kd,
        tff_peak=args.tff,
        hold_sec=args.hold,
        speed_up=args.speed_up,
        speed_down=args.speed_down,
        can_iface=args.can,
        can_id=args.id,
    )


if __name__ == "__main__":
    main()
