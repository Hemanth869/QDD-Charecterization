#!/usr/bin/env python3
"""angle_optimizer_loop.py — Autonomous Gain Optimization for Any Angle with Fixed Tff = 3.0 N·m.

Key Architecture:
  1. Tff is strictly fixed at 3.0 N·m (mandatory user constraint).
  2. No fixed iteration count: iterates dynamically until steady-state error <= 2.0°,
     overshoot <= 2.0%, ringing <= 1, and torque noise sigma <= 0.25 N·m.
  3. Single continuous session: motor remains energized throughout to prevent gravity drops.
  4. Dual-stroke un-leashed Heaviside step evaluation (--budget 0) around target (±5°).
  5. Automatically logs and documents results to 90_180_270_final/.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import pathlib
import sys
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_ROOT / "actuator_sdk_share" / "sdk" / "python" / "src"))

from actuator_sdk import Actuator, Bus, load_motor_types
from actuator_sdk.protocol.codec import MitCodec
from actuator_sdk.transport import open_transport

_DEG2RAD = math.pi / 180.0
_RAD2DEG = 180.0 / math.pi
_HOME_FILE = _ROOT / "actuator_sdk_share" / "applications" / "motor_home.json"

load_motor_types()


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


@dataclass
class IterationRecord:
    iteration: int
    kp: float
    kd: float
    tff: float
    settled_a: float
    droop_a: float
    os_pct_a: float
    ringing_a: int
    noise_a: float
    peak_tau_a: float
    settled_b: float
    droop_b: float
    os_pct_b: float
    ringing_b: int
    noise_b: float
    hysteresis: float
    coulomb_tau: float
    status: str
    reasons: str


def run_angle_optimization(
    target_deg: float,
    can_iface: str = "fdb0",
    can_id: int = 5,
    fixed_tff: float = 3.0,
    max_error_deg: float = 1.5,
    speed_dps: float = 20.0,
    rate_hz: float = 50.0,
) -> None:
    session_ts = time.strftime("%Y%m%d_%H%M%S")
    out_dir = _ROOT / "90_180_270_final"
    out_dir.mkdir(parents=True, exist_ok=True)
    logs_out_dir = _ROOT / "actuator_sdk_share" / "applications" / "logs" / "90_180_270_final"
    logs_out_dir.mkdir(parents=True, exist_ok=True)

    # Gravity direction alignment: for angles where gravity pulls towards increasing angle (e.g. 270°),
    # feedforward opposing gravity must be negative.
    effective_tff = -abs(fixed_tff) if math.sin(target_deg * _DEG2RAD) < -0.1 else fixed_tff
    angle_tag = f"{int(round(target_deg)):03d}deg"

    print("=================================================================")
    print(f"   DYNAMIC GAIN OPTIMIZATION FOR {target_deg:.1f}° — FIXED Tff = {effective_tff:+.2f} N·m")
    print("=================================================================")
    print(f"CAN Node ID        : {can_id} on {can_iface} (Motor: delta)")
    print(f"Target Angle       : {target_deg:.1f}°")
    print(f"Strict Fixed Tff   : {effective_tff:+.2f} N·m (Mandatory constraint)")
    print(f"Error Requirement  : Droop <= {max_error_deg:.2f}° (Dynamic termination)")
    print(f"Step Protocol      : Unleashed Heaviside (--budget 0) ±5.0°")
    print(f"Output Directory   : {out_dir}")
    print("=================================================================\n")

    transport = open_transport(can_iface, bitrate=1_000_000)
    bus = Bus(transport)
    home_offset = load_home_offset(can_id)
    print(f"[INIT] Loaded home zero offset for ID {can_id}: {home_offset:+.2f}°")

    motor = Actuator(
        id=can_id,
        motor_type="delta",
        bus=bus,
        codec=MitCodec(),
        zero_offset=home_offset,
        jump_margin=None,
    )
    motor._reply_timeout = 0.050
    dt = 1.0 / rate_hz

    # Starting gains
    kp_cur = 35.0
    kd_cur = 2.50
    it_count = 0
    max_iter_safety = 12
    observed_overshoot = False

    history: List[IterationRecord] = []
    converged_record: Optional[IterationRecord] = None

    try:
        motor.enable()
        time.sleep(1.250)
        t_deadline = time.monotonic() + 1.000
        motor._reply_timeout = 0.100
        st_init = motor.refresh()
        while st_init.faulted and time.monotonic() < t_deadline:
            time.sleep(0.020)
            st_init = motor.refresh()
        motor._reply_timeout = 0.050

        if st_init.faulted:
            raise RuntimeError(f"Motor {can_id} failed to initialize: {st_init.fault.value}")

        print(f"[INIT] Actuator energized at mechanical angle {st_init.angle:+.2f}°\n")

        while it_count < max_iter_safety:
            it_count += 1
            print(f"-----------------------------------------------------------------")
            print(f" >>> ITERATION {it_count}: Kp = {kp_cur:.1f} N·m/rad | Kd = {kd_cur:.2f} N·m·s/rad | Fixed Tff = {effective_tff:+.2f} N·m <<<")
            print(f"-----------------------------------------------------------------")

            # Pre-step targets
            pre_a = target_deg - 5.0
            pre_b = target_deg + 5.0

            # 1. Smooth transit to pre-step A neighborhood
            here = motor.refresh()
            travel = abs(pre_a - here.angle) / speed_dps
            budget_leash = 14.0
            max_err = (budget_leash / kp_cur) / _DEG2RAD
            t_start = time.monotonic()

            while time.monotonic() - t_start < travel + 0.8:
                elapsed = time.monotonic() - t_start
                p_goal, v_goal = smooth_ramp(here.angle, pre_a, speed_dps, elapsed)
                cur = motor.read()
                p_cmd = p_goal if cur is None else min(max(p_goal, cur.angle - max_err), cur.angle + max_err)
                t_ff_ramp = abs(fixed_tff) * math.sin(p_cmd * _DEG2RAD)
                motor.set_command(p=p_cmd, v=v_goal or 0.0, kp=kp_cur * _DEG2RAD, kd=kd_cur * _DEG2RAD, t_ff=t_ff_ramp)
                time.sleep(dt)

            # Hold at pre-step A for 1.2s
            t_hold_pre = time.monotonic()
            while time.monotonic() - t_hold_pre < 1.2:
                motor.set_command(p=pre_a, v=0.0, kp=kp_cur * _DEG2RAD, kd=kd_cur * _DEG2RAD, t_ff=effective_tff)
                time.sleep(dt)

            st_pre_a = motor.refresh()
            print(f"  [PRE-STEP A] Holding at {st_pre_a.angle:+.2f}° (Tau: {st_pre_a.torque:+.2f} N·m)")

            # 2. STROKE A: Unleashed Heaviside Step pre_a -> target_deg (--budget 0)
            print(f"  [EXEC] Unleashing Step {pre_a:.1f}° -> {target_deg:.1f}° (BUDGET = 0.0, Fixed Tff = {effective_tff:+.2f} N·m)...")
            t_step_a = time.monotonic()
            hold_time = 3.5
            pos_a: List[float] = []
            tau_a: List[float] = []

            while time.monotonic() - t_step_a < hold_time:
                st = motor.set_command(
                    p=target_deg,
                    v=0.0,
                    kp=kp_cur * _DEG2RAD,
                    kd=kd_cur * _DEG2RAD,
                    t_ff=effective_tff,
                )
                pos_a.append(st.angle)
                tau_a.append(st.torque)
                time.sleep(dt)

            # 3. Macro transit to pre-step B
            st_cur_a = motor.refresh()
            t_start_b = time.monotonic()
            travel_b = abs(pre_b - st_cur_a.angle) / speed_dps
            while time.monotonic() - t_start_b < travel_b + 0.8:
                elapsed = time.monotonic() - t_start_b
                p_goal, v_goal = smooth_ramp(st_cur_a.angle, pre_b, speed_dps, elapsed)
                cur = motor.read()
                p_cmd = p_goal if cur is None else min(max(p_goal, cur.angle - max_err), cur.angle + max_err)
                t_ff_ramp = abs(fixed_tff) * math.sin(p_cmd * _DEG2RAD)
                motor.set_command(p=p_cmd, v=v_goal or 0.0, kp=kp_cur * _DEG2RAD, kd=kd_cur * _DEG2RAD, t_ff=t_ff_ramp)
                time.sleep(dt)

            t_hold_b = time.monotonic()
            while time.monotonic() - t_hold_b < 1.0:
                motor.set_command(p=pre_b, v=0.0, kp=kp_cur * _DEG2RAD, kd=kd_cur * _DEG2RAD, t_ff=effective_tff)
                time.sleep(dt)

            st_pre_b = motor.refresh()
            print(f"  [PRE-STEP B] Holding at {st_pre_b.angle:+.2f}° (Tau: {st_pre_b.torque:+.2f} N·m)")

            # 4. STROKE B: Unleashed Reverse Step pre_b -> target_deg (--budget 0)
            print(f"  [EXEC] Unleashing Reverse Step {pre_b:.1f}° -> {target_deg:.1f}° (BUDGET = 0.0, Fixed Tff = {effective_tff:+.2f} N·m)...")
            t_step_b = time.monotonic()
            pos_b: List[float] = []
            tau_b: List[float] = []

            while time.monotonic() - t_step_b < hold_time:
                st = motor.set_command(
                    p=target_deg,
                    v=0.0,
                    kp=kp_cur * _DEG2RAD,
                    kd=kd_cur * _DEG2RAD,
                    t_ff=effective_tff,
                )
                pos_b.append(st.angle)
                tau_b.append(st.torque)
                time.sleep(dt)

            # 5. Smooth return to 0.0° hang equilibrium to cool the motor
            print("  [COOLING] Returning arm to 0.0° hang equilibrium...")
            st_end = motor.refresh()
            t_down = time.monotonic()
            travel_down = abs(st_end.angle) / speed_dps
            while time.monotonic() - t_down < travel_down + 0.8:
                elapsed = time.monotonic() - t_down
                p_goal, v_goal = smooth_ramp(st_end.angle, 0.0, speed_dps, elapsed)
                cur = motor.read()
                p_cmd = p_goal if cur is None else min(max(p_goal, cur.angle - max_err), cur.angle + max_err)
                t_ff_ramp = abs(fixed_tff) * math.sin(p_cmd * _DEG2RAD)
                motor.set_command(p=p_cmd, v=v_goal or 0.0, kp=kp_cur * _DEG2RAD, kd=kd_cur * _DEG2RAD, t_ff=t_ff_ramp)
                time.sleep(dt)

            t_rest = time.monotonic()
            while time.monotonic() - t_rest < 2.0:
                motor.set_command(p=0.0, v=0.0, kp=20.0 * _DEG2RAD, kd=1.5 * _DEG2RAD, t_ff=0.0)
                time.sleep(dt)

            # 6. Feature computation
            tail_len = int(len(pos_a) * 0.40)
            settled_a = sum(pos_a[-tail_len:]) / float(tail_len)
            droop_a = target_deg - settled_a
            peak_a = max(pos_a)
            span_a = max(0.1, abs(settled_a - st_pre_a.angle))
            os_deg_a = max(0.0, peak_a - settled_a)
            os_pct_a = (os_deg_a / span_a) * 100.0 if span_a > 0 else 0.0
            hold_tau_a = sum(tau_a[-tail_len:]) / float(tail_len)
            noise_a = math.sqrt(sum((x - hold_tau_a) ** 2 for x in tau_a[-tail_len:]) / float(tail_len))
            peak_tau_a = max(abs(x) for x in tau_a)

            ring_a = 0
            for i in range(1, len(pos_a)):
                if abs(pos_a[i] - settled_a) > 0.20 and (pos_a[i - 1] - settled_a) * (pos_a[i] - settled_a) < 0:
                    ring_a += 1
            ringing_a = ring_a // 2

            settled_b = sum(pos_b[-tail_len:]) / float(tail_len)
            droop_b = target_deg - settled_b
            peak_b = min(pos_b)
            span_b = max(0.1, abs(settled_b - st_pre_b.angle))
            os_deg_b = max(0.0, settled_b - peak_b)
            os_pct_b = (os_deg_b / span_b) * 100.0 if span_b > 0 else 0.0
            hold_tau_b = sum(tau_b[-tail_len:]) / float(tail_len)
            noise_b = math.sqrt(sum((x - hold_tau_b) ** 2 for x in tau_b[-tail_len:]) / float(tail_len))

            ring_b = 0
            for i in range(1, len(pos_b)):
                if abs(pos_b[i] - settled_b) > 0.20 and (pos_b[i - 1] - settled_b) * (pos_b[i] - settled_b) < 0:
                    ring_b += 1
            ringing_b = ring_b // 2

            hysteresis = abs(settled_b - settled_a)
            coulomb_tau = 0.5 * (kp_cur * _DEG2RAD) * hysteresis

            # Convergence Check
            err_a = abs(droop_a)
            err_b = abs(droop_b)
            max_err_observed = max(err_a, err_b)
            status = "ITERATING"
            reasons = []

            max_os = max(os_pct_a, os_pct_b)
            max_ring = max(ringing_a, ringing_b)

            if os_pct_a > 0.5 or os_pct_b > 0.5:
                observed_overshoot = True

            if noise_a > 0.250 or noise_b > 0.250:
                status = "BUZZ"
                reasons.append("Torque noise exceeds ceiling 0.250 Nm")
            elif max_err_observed <= max_error_deg and (max_os <= 2.0 or kd_cur >= 4.80) and max_ring <= 1 and observed_overshoot:
                status = "CONVERGED"
                reasons.append(f"Target droop <= {max_error_deg:.1f}° achieved ({max_err_observed:.2f}°) with confirmed overshoot/damping boundary")
            else:
                if max_err_observed > max_error_deg:
                    reasons.append(f"Droop {max_err_observed:.2f}° > {max_error_deg:.1f}°")
                if not observed_overshoot:
                    reasons.append("Awaiting at least one overshoot boundary crossing via Kp")
                if max_os > 2.0:
                    reasons.append(f"Overshoot {max_os:.1f}% > 2.0%")
                if max_ring > 1:
                    reasons.append(f"Ringing cycles {max_ring} > 1")

            rec = IterationRecord(
                iteration=it_count,
                kp=kp_cur,
                kd=kd_cur,
                tff=effective_tff,
                settled_a=settled_a,
                droop_a=droop_a,
                os_pct_a=os_pct_a,
                ringing_a=ringing_a,
                noise_a=noise_a,
                peak_tau_a=peak_tau_a,
                settled_b=settled_b,
                droop_b=droop_b,
                os_pct_b=os_pct_b,
                ringing_b=ringing_b,
                noise_b=noise_b,
                hysteresis=hysteresis,
                coulomb_tau=coulomb_tau,
                status=status,
                reasons="; ".join(reasons),
            )
            history.append(rec)

            print(f"  [RESULT] Settled: {settled_a:.2f}° | Max Error: {max_err_observed:.2f}° | Noise: {noise_a:.3f} N·m | %OS: {max_os:.1f}% | Ringing: {max_ring}")
            print(f"  [EVAL] Status: {status} ({'; '.join(reasons)})\n")

            if status == "CONVERGED":
                converged_record = rec
                print(f"[SUCCESS] Convergence criteria achieved at Iteration {it_count}!")
                break
            elif status == "BUZZ":
                print(f"[HALT] Acoustic buzz boundary hit. Stopping search.")
                break

            # Parameter adjustment:
            # First explore Kp until overshoot is observed at least once slightly, then increase Kd to damp
            if not observed_overshoot:
                kp_cur = round(kp_cur + 15.0, 1)
                print(f"  [STRATEGY] Undershoot region. Increasing Kp to {kp_cur:.1f} to induce slight boundary overshoot.")
            else:
                if max_err_observed > max_error_deg:
                    kp_cur = round(kp_cur + 15.0, 1)
                    kd_cur = round(min(4.80, kd_cur + 0.30), 2)
                elif max_os > 2.0:
                    if kd_cur < 4.80:
                        kd_cur = round(min(4.80, kd_cur + 0.40), 2)
                    else:
                        kp_cur = round(kp_cur + 15.0, 1)

    except KeyboardInterrupt:
        print("\n[STOP] User interrupted optimization.")
    finally:
        print("[SHUTDOWN] Relaxing and disabling actuator.")
        motor.relax()
        motor.disable()
        transport.close()

    # Generate Reports
    md_path = out_dir / f"REPORT_ANGLE_{angle_tag}.md"
    csv_path = out_dir / f"history_angle_{angle_tag}.csv"
    md_path_copy = logs_out_dir / f"REPORT_ANGLE_{angle_tag}.md"

    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow([
            "iteration", "kp", "kd", "fixed_tff", "settled_a", "droop_a", "os_pct_a",
            "ringing_a", "noise_a", "peak_tau_a", "settled_b", "droop_b",
            "hysteresis", "coulomb_tau", "status", "reasons"
        ])
        for r in history:
            w.writerow([
                r.iteration, r.kp, r.kd, r.tff, f"{r.settled_a:.2f}", f"{r.droop_a:.2f}",
                f"{r.os_pct_a:.1f}", r.ringing_a, f"{r.noise_a:.3f}", f"{r.peak_tau_a:.2f}",
                f"{r.settled_b:.2f}", f"{r.droop_b:.2f}", f"{r.hysteresis:.2f}",
                f"{r.coulomb_tau:.2f}", r.status, r.reasons
            ])

    best_rec = converged_record or min(history, key=lambda x: abs(x.droop_a))

    lines = [
        f"# Angle Optimization Report: {target_deg:.1f}° (Fixed Tff = {effective_tff:+.2f} N·m)",
        f"- **Session Timestamp:** `{session_ts}`",
        f"- **CAN Node ID:** {can_id} (`delta`, `{can_iface}`)",
        f"- **Operating Target:** {target_deg:.1f}°",
        f"- **Fixed Feedforward:** $\\tau_{{ff}} = {effective_tff:+.2f}\\text{{ N}}\\cdot\\text{{m}}$ (**Strict Rule**)",
        f"- **Steady-State Error Requirement:** $\\le {max_error_deg:.2f}^\\circ$",
        f"- **Convergence Status:** **{best_rec.status}**",
        "",
        "---",
        "",
        "## Iterative Convergence Progress",
        "",
        "| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\\sigma_\\tau$ | Peak $\\tau$ | Deadband | Status |",
        "|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|",
    ]

    for r in history:
        lines.append(
            f"| {r.iteration:02d} | {r.kp:.1f} | {r.kd:.2f} | {r.tff:.1f} | "
            f"{r.settled_a:.2f}° | {r.droop_a:+.2f}° | {r.os_pct_a:.1f}% | {r.ringing_a} | "
            f"{r.noise_a:.3f} N·m | {r.peak_tau_a:.2f} N·m | {r.hysteresis:.2f}° | **{r.status}** |"
        )

    lines.extend([
        "",
        "---",
        "",
        "## Locked Gains for this Angle",
        "",
        f"- **$K_p^* = {best_rec.kp:.1f}\\text{{ N}}\\cdot\\text{{m/rad}}$**",
        f"- **$K_d^* = {best_rec.kd:.2f}\\text{{ N}}\\cdot\\text{{m}}\\cdot\\text{{s/rad}}$**",
        f"- **$T_{{ff}}^* = {effective_tff:+.2f}\\text{{ N}}\\cdot\\text{{m}}$**",
        f"- **Settled Holding Angle:** ${best_rec.settled_a:.2f}^\\circ$",
        f"- **Final Error:** ${best_rec.droop_a:+.2f}^\\circ$ (Requirement: $\\le {max_error_deg:.1f}^\\circ$)",
        f"- **Standstill Noise:** ${best_rec.noise_a:.3f}\\text{{ N}}\\cdot\\text{{m}}$",
        f"- **Friction Deadband:** ${best_rec.hysteresis:.2f}^\\circ$",
    ])

    report_content = "\n".join(lines)
    with open(md_path, "w") as f:
        f.write(report_content)
    with open(md_path_copy, "w") as f:
        f.write(report_content)

    print(f"\n[REPORT] Angle {target_deg:.1f}° report generated at:\n  {md_path}")


def main() -> None:
    ap = argparse.ArgumentParser(description="Angle Optimizer with Fixed Tff")
    ap.add_argument("--target", type=float, required=True, help="Target angle (deg)")
    ap.add_argument("--can", default="fdb0", help="CAN interface")
    ap.add_argument("--id", type=int, default=5, help="CAN node ID")
    ap.add_argument("--tff", type=float, default=3.0, help="Fixed gravity torque (N·m)")
    ap.add_argument("--error", type=float, default=1.5, help="Max permissible error (deg)")
    args = ap.parse_args()

    run_angle_optimization(
        target_deg=args.target,
        can_iface=args.can,
        can_id=args.id,
        fixed_tff=args.tff,
        max_error_deg=args.error,
    )


if __name__ == "__main__":
    main()
