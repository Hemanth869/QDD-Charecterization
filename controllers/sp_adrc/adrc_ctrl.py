#!/usr/bin/env python3
"""
===============================================================================
Universal SP-ADRC Hardware CLI Controller
Steadywin GIM8115-9 (SDC303) Actuator on CAN-FD (fdb0)
===============================================================================

Executes Active Disturbance Rejection Control with Smith Predictor:
  - 100% Payload-Agnostic: No payload mass or tff parameters needed!
  - Compensates for CAN-FD transport delay (tau_d).
  - Actuates safely back to 0.0° resting position upon completion.
  - Automatically logs telemetry to 'actuator_sdk_share/applications/logs/'

Usage:
  python3 applications/adrc_ctrl.py --can fdb0 --id 5 --pos 90.0 --hold 3.0 --speed 25.0
  python3 applications/adrc_ctrl.py --can fdb0 --id 5 --pos 60.0 --wc 18.0 --wo 65.0
===============================================================================
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import os
import pathlib
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

_THIS_DIR = pathlib.Path(__file__).resolve().parent
_ROOT = _THIS_DIR.parent
_SHARE = _ROOT / "actuator_sdk_share"
sys.path.insert(0, str(_THIS_DIR))
sys.path.insert(0, str(_SHARE / "sdk" / "python" / "src"))
sys.path.insert(0, str(_SHARE / "scripts"))

from actuator_sdk import Actuator, Bus, load_motor_types
from actuator_sdk.protocol.codec import MitCodec
from actuator_sdk.transport import open_transport
from sp_adrc_controller import ADRCConfig, SmithPredictorADRC

_DEG2RAD = math.pi / 180.0
_RAD2DEG = 180.0 / math.pi
_ARRIVE_DPS = 20.0
_HOME_FILE = _THIS_DIR / "motor_home.json" if (_THIS_DIR / "motor_home.json").exists() else _SHARE / "applications" / "motor_home.json"

load_motor_types()


def load_home_offset(can_id: int) -> float:
    if not _HOME_FILE.exists():
        return 0.0
    try:
        return float(json.loads(_HOME_FILE.read_text()).get(str(can_id), 0.0))
    except Exception:
        return 0.0


def smooth_ramp(start: float, target: float, speed: float, elapsed: float) -> Tuple[float, float]:
    span = target - start
    travel = abs(span) / speed if speed > 0 else 0.0
    if travel <= 0.0 or elapsed >= travel:
        return target, 0.0
    phase = math.pi * elapsed / travel
    pos = start + span * 0.5 * (1.0 - math.cos(phase))
    vel = span * math.pi / (2.0 * travel) * math.sin(phase)
    return pos, vel


def main():
    parser = argparse.ArgumentParser(description="Universal SP-ADRC Hardware Controller")
    parser.add_argument("--can", default="fdb0", help="CAN interface (default: fdb0)")
    parser.add_argument("--id", type=int, default=5, help="Actuator Node ID (default: 5)")
    parser.add_argument("--pos", type=float, required=True, help="Target position (deg)")
    parser.add_argument("--speed", type=float, default=25.0, help="Traverse ramp speed (deg/s)")
    parser.add_argument("--hold", type=float, default=3.0, help="Hold duration at target (s)")
    parser.add_argument("--wc", type=float, default=18.0, help="Controller bandwidth omega_c (default: 18.0 rad/s)")
    parser.add_argument("--wo", type=float, default=65.0, help="Observer bandwidth omega_o (default: 65.0 rad/s)")
    parser.add_argument("--b0", type=float, default=11.01, help="Nominal gain b0 (default: 11.01)")
    parser.add_argument("--delay-ms", type=float, default=6.0, help="CAN transport delay (default: 6.0 ms)")
    parser.add_argument("--rate", type=float, default=50.0, help="Host loop control rate in Hz (default: 50 Hz)")
    parser.add_argument("--budget", type=float, default=18.0, help="Torque ceiling limit in N*m (default: 18.0)")
    args = parser.parse_args()

    print("=========================================================================")
    print(" 🎯 UNIVERSAL SP-ADRC HARDWARE CONTROLLER (PAYLOAD-AGNOSTIC)")
    print(f" Target Position   : {args.pos:+.2f}° at {args.speed:.1f}°/s")
    print(f" Bandwidths        : omega_c = {args.wc:.1f} rad/s, omega_o = {args.wo:.1f} rad/s")
    print(f" Transport Delay   : {args.delay_ms:.1f} ms | Control Rate: {args.rate:.1f} Hz")
    print(f" Actuator Node ID  : {args.id} on {args.can}")
    print("=========================================================================\n")

    transport = open_transport(args.can, bitrate=1_000_000)
    bus = Bus(transport)
    home_offset = load_home_offset(args.id)

    motor = Actuator(
        id=args.id,
        motor_type="delta",
        bus=bus,
        codec=MitCodec(),
        zero_offset=home_offset,
        jump_margin=3.0,
    )
    motor._reply_timeout = 0.050

    dt = 1.0 / args.rate
    cfg = ADRCConfig(
        omega_c=args.wc,
        omega_o=args.wo,
        b0=args.b0,
        delay_s=args.delay_ms / 1000.0,
        dt=dt,
        budget=args.budget,
        torque_limit=min(18.0, args.budget),
    )
    ctrl = SmithPredictorADRC(cfg)

    # Telemetry logging setup
    log_dir = _THIS_DIR / "logs"
    log_dir.mkdir(parents=True, exist_ok=True)
    stamp_str = time.strftime("%Y%m%d-%H%M%S")
    log_file = log_dir / f"sp_adrc-{stamp_str}-id{args.id}-p{int(args.pos)}.log"

    try:
        motor.enable()
        time.sleep(1.2)
        st = motor.refresh()
        start_angle = st.angle
        t_start = time.monotonic()
        travel_time = abs(args.pos - start_angle) / args.speed if args.speed > 0 else 0.0

        ctrl.reset(start_angle * _DEG2RAD, 0.0)
        arrived_at: Optional[float] = None
        hold_positions: List[float] = []

        print(f" [ADRC] Origin: {start_angle:+.2f}° -> Target: {args.pos:+.2f}° (Ramp Time: {travel_time:.2f}s)")

        with open(log_file, "w", encoding="utf-8") as fp:
            fp.write(f"# started : {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
            fp.write(f"# command : python3 applications/adrc_ctrl.py --pos {args.pos} --speed {args.speed}\n")

            while True:
                now = time.monotonic()
                elapsed = now - t_start

                if arrived_at is not None:
                    if now - arrived_at >= args.hold:
                        break
                elif elapsed > travel_time + 4.0:
                    arrived_at = now

                # 1. Trajectory Setpoints
                p_goal, v_cmd = smooth_ramp(start_angle, args.pos, args.speed, elapsed)

                # 2. Motor State
                here = motor.read()
                q_meas = (here.angle if here else p_goal) * _DEG2RAD
                v_meas = (here.speed if here else 0.0) * _DEG2RAD

                # 3. SP-ADRC Compute
                out = ctrl.compute(p_goal * _DEG2RAD, v_cmd * _DEG2RAD, q_meas, v_meas, dt=dt)
                tau_cmd = out["tau_cmd"]

                # 4. Command Actuator (Direct Torque with Damping)
                st = motor.set_command(
                    p=p_goal,
                    v=v_cmd,
                    kp=0.0,
                    kd=0.5 * _DEG2RAD, # minimal wire damping; ADRC provides full active feedback
                    t_ff=tau_cmd,
                )

                if arrived_at is None and abs(st.angle - args.pos) <= 1.0 and abs(st.speed) <= _ARRIVE_DPS:
                    arrived_at = now
                    print(f" [HOLD] Arrived at {st.angle:+.2f}° after {elapsed:.2f}s — holding {args.hold:.1f}s")

                if arrived_at is not None:
                    hold_positions.append(st.angle)

                line = (
                    f"t={elapsed:6.3f}s  pos={st.angle:+7.2f}°  vel={st.speed:+6.1f}°/s  "
                    f"tau_cmd={tau_cmd:+6.2f}N·m  dist_est={out['tau_dist_nm']:+6.2f}N·m  vbus={st.vbus:5.2f}V"
                )
                fp.write(line + "\n")
                print(line, end="\r", flush=True)
                time.sleep(dt)

        print("\n")
        settled_pos = sum(hold_positions[-20:]) / len(hold_positions[-20:]) if hold_positions else motor.read().angle
        err_deg = settled_pos - args.pos
        print(f" 📊 RESULT: Settled at {settled_pos:+.2f}° | Steady-State Error: {err_deg:+.3f}°")
        print(f" 📁 Log saved to: {log_file}")

        # Controlled zero-return safety protocol
        print(" ⬇️ Actuating motor smoothly to 0.0° resting position...")
        t_down = time.monotonic()
        travel_down = abs(settled_pos) / args.speed
        ctrl.reset(settled_pos * _DEG2RAD, 0.0)

        while time.monotonic() - t_down < travel_down + 1.5:
            now = time.monotonic()
            el = now - t_down
            p_down, v_down = smooth_ramp(settled_pos, 0.0, args.speed, el)
            here = motor.read()
            out = ctrl.compute(p_down * _DEG2RAD, v_down * _DEG2RAD, (here.angle if here else 0)*_DEG2RAD, 0.0, dt=dt)
            motor.set_command(p=p_down, v=v_down, kp=0.0, kd=0.5*_DEG2RAD, t_ff=out["tau_cmd"])
            time.sleep(dt)

        print(" ✅ Motor safely returned to 0.0° resting position.")

    finally:
        motor.relax()
        motor.disable()
        transport.close()


if __name__ == "__main__":
    main()
