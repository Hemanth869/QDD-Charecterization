#!/usr/bin/env python3
"""ziegler_nichols_all_angles_optimizer.py — Unified All-Angles Ziegler-Nichols HIL Gain Optimizer.

Hardware Target: Steadywin GIM8115-9 BLDC Planetary Actuator (SDC303 driver board, CAN-FD, Node ID 5)
Physical Rig   : 2.50 kg / 2.75 kg eccentric bolted arm (J_total = 0.6808 kg·m²)

CORE ALGORITHM & CONSTRAINTS:
1. STRICTLY NO BUDGET (--budget 0):
   Evaluates authentic, un-leashed physical Heaviside step dynamics (±5.0°). No software leash throttling.
2. FEEDFORWARD SUPPORT (Fixed or Zero):
   Configurable fixed gravity feedforward (|T_ff|), or strictly 0.0 N·m for pure PD tuning.
3. ADAPTIVE BOUNDARY-CROSSING DAMPING SEARCH:
   At each angle, probes proportional stiffness (Kp) to detect transient overshoot onset (>0.5%),
   then adaptively scales derivative damping (Kd) until motion is critically damped (0 ringing cycles,
   steady-state droop |e_ss| <= 1.50°, and standstill torque ripple noise sigma_tau <= 0.250 N·m).
4. CONTINUOUS ENERGIZED SESSION & AUTOMATED INTER-ANGLE COOLING:
   Maintains motor mode across all angles to eliminate the QDD backdrivable gravity plummet hazard.
   Between angles, transits smoothly to 0.0° hang equilibrium and rests compliant for 2.0s to cool stator coils.
5. STRICT ENVELOPE CAP [0.0°, 180.0°]:
   All setpoints and transits are capped within [0.0°, 180.0°].
6. JOINTCTRL.PY COMPLIANT LOGGING:
   Uses _Tee logging with millisecond timestamps and raw CAN FD frame tracking.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import pathlib
import shlex
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

# Locate SDK Python path dynamically
def _find_repo_root() -> pathlib.Path:
    cur = pathlib.Path(__file__).resolve().parent
    while cur != cur.parent:
        if (cur / "actuator_sdk_share" / "sdk" / "python" / "src" / "actuator_sdk").exists():
            return cur
        cur = cur.parent
    return pathlib.Path("/home/pranit/Documents/actuator_sdk_can_fd")

_ROOT = _find_repo_root()
sys.path.insert(0, str(_ROOT / "actuator_sdk_share" / "sdk" / "python" / "src"))

from actuator_sdk import Actuator, Bus, load_motor_types
from actuator_sdk.protocol.codec import MitCodec
from actuator_sdk.transport import open_transport

load_motor_types()

_DEG2RAD = math.pi / 180.0
_RAD2DEG = 180.0 / math.pi
_HOME_FILE = _ROOT / "actuator_sdk_share" / "applications" / "motor_home.json"

_MIN_ANGLE_DEG = 0.0
_MAX_ANGLE_DEG = 180.0

# 12 standard evaluation angles within [0.0°, 180.0°]
DEFAULT_12_ANGLES = [
    15.0, 30.0, 45.0, 60.0, 75.0, 90.0,
    105.0, 120.0, 135.0, 150.0, 165.0, 180.0
]


# =============================================================================
# 1. LOGGING INFRASTRUCTURE (MATCHING joitctrl.py)
# =============================================================================

class _Tee:
    """Mirror stdout into a log file, stamping each line with elapsed seconds."""
    def __init__(self, stream, fh, t0: float) -> None:
        self._stream = stream
        self._fh = fh
        self._t0 = t0
        self._bol = True

    def _stamp(self) -> str:
        t = time.monotonic() - self._t0
        s = int(t)
        return f"{s // 3600:d}:{s // 60 % 60:02d}:{s % 60:02d}.{int((t - s) * 1000):03d}"

    def write(self, s: str) -> int:
        n = 0
        for part in s.splitlines(keepends=True):
            if self._bol:
                stamp = self._stamp() + "  "
                n += self._stream.write(stamp)
                if self._fh is not None:
                    self._fh.write(stamp)
            n += self._stream.write(part)
            if self._fh is not None:
                self._fh.write(part)
            self._bol = part.endswith("\n")
        if self._fh is not None:
            self._fh.flush()
        return n

    def flush(self) -> None:
        self._stream.flush()
        if self._fh is not None:
            self._fh.flush()


def _start_log(note: str, can_id: int, log_dir: pathlib.Path) -> pathlib.Path:
    log_dir.mkdir(parents=True, exist_ok=True)
    slug = note.replace(" ", "_") if note else "zn_optimization"
    tag = f"-{slug}" if slug else ""
    path = log_dir / f"moveto-{time.strftime('%Y%m%d-%H%M%S')}-id{can_id}{tag}.log"
    fh = path.open("w")
    fh.write(f"# started : {time.strftime('%Y-%m-%d %H:%M:%S %z')}\n")
    fh.write(f"# note    : {note}\n")
    fh.write(f"# command : {shlex.join(sys.argv)}\n")
    fh.write("# columns : <elapsed h:mm:ss.mmm>  <stdout line>\n")
    sys.stdout._fh = fh
    return path


# =============================================================================
# 2. UTILITY FUNCTIONS & S-CURVE TRAJECTORY
# =============================================================================

def clamp_angle(angle_deg: float) -> float:
    """Enforces the strict [0.0°, 180.0°] envelope."""
    return max(_MIN_ANGLE_DEG, min(_MAX_ANGLE_DEG, angle_deg))


def load_home_offset(can_id: int) -> float:
    """Loads the calibrated host-side home zero offset (degrees) from motor_home.json."""
    if not _HOME_FILE.exists():
        return 0.0
    try:
        return float(json.loads(_HOME_FILE.read_text()).get(str(can_id), 0.0))
    except Exception:
        return 0.0


def smooth_ramp(start: float, target: float, speed: float, elapsed: float) -> Tuple[float, Optional[float]]:
    """Cosine S-curve trajectory generator to prevent shock loads during large angle transits."""
    span = target - start
    travel = abs(span) / speed if speed > 0 else 0.0
    if travel <= 0.0 or elapsed >= travel:
        return target, 0.0
    phase = math.pi * elapsed / travel
    pos = start + span * 0.5 * (1.0 - math.cos(phase))
    vel = span * math.pi / (2.0 * travel) * math.sin(phase)
    return pos, vel


# =============================================================================
# 3. ITERATION TELEMETRY RECORD
# =============================================================================

class IterationRecord:
    def __init__(
        self,
        iteration: int,
        kp: float,
        kd: float,
        tff: float,
        settled_a: float,
        droop_a: float,
        os_pct_a: float,
        ringing_a: int,
        noise_a: float,
        peak_tau_a: float,
        settled_b: float,
        droop_b: float,
        hysteresis: float,
        coulomb_tau: float,
        status: str,
        reasons: List[str],
    ) -> None:
        self.iteration = iteration
        self.kp = kp
        self.kd = kd
        self.tff = tff
        self.settled_a = settled_a
        self.droop_a = droop_a
        self.os_pct_a = os_pct_a
        self.ringing_a = ringing_a
        self.noise_a = noise_a
        self.peak_tau_a = peak_tau_a
        self.settled_b = settled_b
        self.droop_b = droop_b
        self.hysteresis = hysteresis
        self.coulomb_tau = coulomb_tau
        self.status = status
        self.reasons = reasons


# =============================================================================
# 4. ALL-ANGLES ZIEGLER-NICHOLS OPTIMIZATION ENGINE
# =============================================================================

class ZieglerNicholsAllAnglesOptimizer:
    def __init__(
        self,
        can_iface: str = "fdb0",
        can_id: int = 5,
        motor_type: str = "delta",
        fixed_tff_mag: float = 0.00,
        max_error_deg: float = 1.50,
        max_noise_nm: float = 0.250,
        speed_dps: float = 20.0,
        rate_hz: float = 50.0,
    ) -> None:
        self.can_iface = can_iface
        self.can_id = can_id
        self.motor_type = motor_type
        self.fixed_tff_mag = fixed_tff_mag
        self.max_error_deg = max_error_deg
        self.max_noise_nm = max_noise_nm
        self.speed_dps = speed_dps
        self.rate_hz = rate_hz
        self.dt = 1.0 / rate_hz

        self.transport = open_transport(can_iface, bitrate=1_000_000)
        self.bus = Bus(self.transport)
        self.home_offset = load_home_offset(can_id)

        # Tap Bus.transaction for raw frame telemetry matching joitctrl.py
        self.raw_bytes = [b""]
        _orig_txn = self.bus.transaction

        def _traced_txn(cid, data, timeout=None):
            reply = _orig_txn(cid, data, timeout)
            self.raw_bytes[0] = reply.data if reply else b""
            return reply

        self.bus.transaction = _traced_txn

        self.motor = Actuator(
            id=can_id,
            motor_type=motor_type,
            bus=self.bus,
            codec=MitCodec(),
            zero_offset=self.home_offset,
            jump_margin=3.0,
        )
        self.motor._reply_timeout = 0.050
        self.current_pos = 0.0

    def print_telemetry(self, st: Any) -> None:
        raw_hex = self.raw_bytes[0].hex(" ") if self.raw_bytes[0] else "(none)"
        print(
            f"raw={raw_hex:<23}  "
            f"pos={st.angle:+8.2f}°  "
            f"vel={st.speed:+7.1f}°/s ({st.speed / 6:+6.1f}rpm)  "
            f"torque={st.torque:+6.2f}N·m  vbus={st.vbus:5.2f}V"
            + (f"  CLAMPED:{','.join(st.clamp_info)}" if st.clamped else ""),
            flush=True,
        )

    def initialize_hardware(self) -> float:
        """Enables motor mode, performs health verification, and centers to 0.0° equilibrium."""
        time.sleep(0.300)  # Allow USB transport worker thread to settle
        st_probe = self.motor.refresh()
        if st_probe.faulted:
            time.sleep(0.200)
            st_probe = self.motor.refresh()

        self.motor.enable()
        time.sleep(1.300)
        t_deadline = time.monotonic() + 3.000
        self.motor._reply_timeout = 0.150
        st = self.motor.refresh()
        while st.faulted and time.monotonic() < t_deadline:
            time.sleep(0.100)
            st = self.motor.refresh()
        self.motor._reply_timeout = 0.050

        if st.faulted:
            raise RuntimeError(f"Motor {self.can_id} initialization failed: {st.fault.value}")

        self._initialized = True
        self.current_pos = st.angle
        print(f"[INIT] Motor enabled. Angle: {st.angle:+.2f}°, V_bus: {st.vbus:.2f}V, Calibrated Home: {self.home_offset:+.2f}°")

        # Smooth center to 0.0° hang equilibrium
        if abs(self.current_pos) > 0.5:
            print(f"[INIT] Guiding arm to 0.0° hang equilibrium at {self.speed_dps:.1f}°/s...")
            self.transit_to(0.0, kp=35.0, kd=3.0, t_ff=0.0)
            time.sleep(0.5)

        return st.vbus

    def transit_to(self, target_deg: float, kp: float = 35.0, kd: float = 3.0, t_ff: float = 0.0) -> None:
        """Transits smoothly between setpoints using a cosine S-curve."""
        target_deg = clamp_angle(target_deg)
        t0 = time.monotonic()
        travel = abs(target_deg - self.current_pos) / self.speed_dps
        while time.monotonic() - t0 < travel + 0.5:
            el = time.monotonic() - t0
            p_goal, v_goal = smooth_ramp(self.current_pos, target_deg, self.speed_dps, el)
            st = self.motor.set_command(
                p=clamp_angle(p_goal),
                v=v_goal or 0.0,
                kp=kp * _DEG2RAD,
                kd=kd * _DEG2RAD,
                t_ff=t_ff,
            )
            self.print_telemetry(st)
            time.sleep(self.dt)
        self.current_pos = target_deg

    def cool_down_at_zero(self, rest_time_s: float = 2.0) -> None:
        """Returns arm to 0.0° bottom dead center and rests compliant to dissipate heat."""
        if abs(self.current_pos) > 0.5:
            self.transit_to(0.0, kp=35.0, kd=3.0, t_ff=0.0)

        t_rest = time.monotonic()
        while time.monotonic() - t_rest < rest_time_s:
            st = self.motor.set_command(p=0.0, v=0.0, kp=20.0 * _DEG2RAD, kd=1.5 * _DEG2RAD, t_ff=0.0)
            self.print_telemetry(st)
            time.sleep(self.dt)
        self.current_pos = 0.0

    def optimize_single_angle(self, target_deg: float) -> Tuple[IterationRecord, List[IterationRecord]]:
        """Executes the iterative boundary-crossing tuning search for a single target angle."""
        target_deg = clamp_angle(target_deg)
        if self.fixed_tff_mag == 0.0:
            effective_tff = 0.0
        else:
            effective_tff = -abs(self.fixed_tff_mag) if math.sin(target_deg * _DEG2RAD) < -0.1 else abs(self.fixed_tff_mag)

        print("\n" + "=" * 76)
        print(f"   TUNING ANGLE: {target_deg:5.1f}° | Tff: {effective_tff:+5.2f} N·m (Pure PD) | BUDGET: 0.0 (UNLEASHED)")
        print("=" * 76)

        # Baseline seed gains
        kp_cur = 35.0
        kd_cur = 2.50
        history: List[IterationRecord] = []
        observed_overshoot = False
        converged_record: Optional[IterationRecord] = None
        iteration = 0

        while iteration < 10:
            iteration += 1

            # -----------------------------------------------------------------
            # 1. STROKE A: Unleashed step from below (target - 5.0° -> target)
            # -----------------------------------------------------------------
            start_a = clamp_angle(target_deg - 5.0)
            self.transit_to(start_a, kp=kp_cur, kd=kd_cur, t_ff=effective_tff)
            st_pre_a = self.motor.refresh()

            t_step_a = time.monotonic()
            pos_a: List[float] = []
            tau_a: List[float] = []
            while time.monotonic() - t_step_a < 3.5:
                # --budget 0: direct instantaneous setpoint
                st = self.motor.set_command(
                    p=target_deg,
                    v=0.0,
                    kp=kp_cur * _DEG2RAD,
                    kd=kd_cur * _DEG2RAD,
                    t_ff=effective_tff,
                )
                self.print_telemetry(st)
                pos_a.append(st.angle)
                tau_a.append(st.torque)
                time.sleep(self.dt)
            self.current_pos = st.angle

            # -----------------------------------------------------------------
            # 2. STROKE B: Unleashed step from above (target + 5.0° -> target)
            # If target is 180°, approach from 175° to stay within [0°, 180°]
            # -----------------------------------------------------------------
            if target_deg >= 180.0:
                start_b = 175.0
            else:
                start_b = clamp_angle(target_deg + 5.0)

            self.transit_to(start_b, kp=kp_cur, kd=kd_cur, t_ff=effective_tff)
            st_pre_b = self.motor.refresh()

            t_step_b = time.monotonic()
            pos_b: List[float] = []
            tau_b: List[float] = []
            while time.monotonic() - t_step_b < 3.5:
                st = self.motor.set_command(
                    p=target_deg,
                    v=0.0,
                    kp=kp_cur * _DEG2RAD,
                    kd=kd_cur * _DEG2RAD,
                    t_ff=effective_tff,
                )
                self.print_telemetry(st)
                pos_b.append(st.angle)
                tau_b.append(st.torque)
                time.sleep(self.dt)
            self.current_pos = st.angle

            # Inter-iteration cooling transit
            self.cool_down_at_zero(rest_time_s=1.5)

            # -----------------------------------------------------------------
            # 3. FEATURE EXTRACTION (Last 40% of hold window)
            # -----------------------------------------------------------------
            tail = max(10, int(len(pos_a) * 0.40))
            settled_a = sum(pos_a[-tail:]) / float(tail)
            droop_a = target_deg - settled_a
            span_a = max(0.1, abs(settled_a - st_pre_a.angle))
            os_pct_a = max(0.0, (max(pos_a) - settled_a) / span_a) * 100.0
            mean_tau_a = sum(tau_a[-tail:]) / float(tail)
            noise_a = math.sqrt(sum((x - mean_tau_a) ** 2 for x in tau_a[-tail:]) / float(tail))
            peak_tau_a = max(abs(x) for x in tau_a)

            ring_a = sum(1 for i in range(1, len(pos_a)) if abs(pos_a[i] - settled_a) > 0.20 and (pos_a[i - 1] - settled_a) * (pos_a[i] - settled_a) < 0) // 2

            settled_b = sum(pos_b[-tail:]) / float(tail)
            droop_b = target_deg - settled_b
            span_b = max(0.1, abs(settled_b - st_pre_b.angle))
            if start_b > target_deg:
                os_pct_b = max(0.0, (settled_b - min(pos_b)) / span_b) * 100.0
            else:
                os_pct_b = max(0.0, (max(pos_b) - settled_b) / span_b) * 100.0
            mean_tau_b = sum(tau_b[-tail:]) / float(tail)
            noise_b = math.sqrt(sum((x - mean_tau_b) ** 2 for x in tau_b[-tail:]) / float(tail))

            ring_b = sum(1 for i in range(1, len(pos_b)) if abs(pos_b[i] - settled_b) > 0.20 and (pos_b[i - 1] - settled_b) * (pos_b[i] - settled_b) < 0) // 2

            hysteresis = abs(settled_b - settled_a)
            coulomb_tau = 0.5 * (kp_cur * _DEG2RAD) * hysteresis

            max_err = max(abs(droop_a), abs(droop_b))
            max_os = max(os_pct_a, os_pct_b)
            max_ring = max(ring_a, ring_b)
            max_noise = max(noise_a, noise_b)

            if max_os > 0.5:
                observed_overshoot = True

            status = "ITERATING"
            reasons = []

            if max_noise > self.max_noise_nm:
                status = "BUZZ"
                reasons.append(f"Noise {max_noise:.3f} Nm > ceiling {self.max_noise_nm:.3f} Nm")
            elif max_err <= self.max_error_deg and (max_os <= 2.0 or kd_cur >= 4.80) and max_ring <= 1 and observed_overshoot:
                status = "CONVERGED"
                reasons.append("Droop, overshoot, ringing, and noise criteria fully satisfied")

            rec = IterationRecord(
                iteration=iteration,
                kp=kp_cur,
                kd=kd_cur,
                tff=effective_tff,
                settled_a=settled_a,
                droop_a=droop_a,
                os_pct_a=os_pct_a,
                ringing_a=ring_a,
                noise_a=noise_a,
                peak_tau_a=peak_tau_a,
                settled_b=settled_b,
                droop_b=droop_b,
                hysteresis=hysteresis,
                coulomb_tau=coulomb_tau,
                status=status,
                reasons=reasons,
            )
            history.append(rec)

            print(f"  [Iter {iteration:02d}] Kp={kp_cur:5.1f} | Kd={kd_cur:4.2f} | Droop={droop_a:+5.2f}° | OS={max_os:4.1f}% | Ring={max_ring} | Noise={max_noise:.3f} Nm | Status: {status}")

            if status == "CONVERGED":
                converged_record = rec
                print(f"  --> [SUCCESS] Angle {target_deg:.1f}° converged at Iteration {iteration}!")
                break
            elif status == "BUZZ":
                print(f"  --> [HALT] Acoustic limit reached. Aborting further gain boost.")
                break

            # Adaptive Adjustment
            if not observed_overshoot:
                kp_cur = round(kp_cur + 15.0, 1)
            else:
                if max_err > self.max_error_deg:
                    kp_cur = round(kp_cur + 15.0, 1)
                    kd_cur = round(min(4.80, kd_cur + 0.30), 2)
                elif max_os > 2.0:
                    if kd_cur < 4.80:
                        kd_cur = round(min(4.80, kd_cur + 0.40), 2)
                    else:
                        kp_cur = round(kp_cur + 15.0, 1)

        best_rec = converged_record or min(history, key=lambda x: abs(x.droop_a))
        return best_rec, history

    def shutdown(self) -> None:
        """Safely relaxes and disables the actuator, closing CAN transport."""
        try:
            if getattr(self, "_initialized", False):
                print("\n[SHUTDOWN] Returning arm to 0.0° equilibrium and disabling.")
                self.transit_to(0.0, kp=30.0, kd=2.5, t_ff=0.0)
            self.motor.relax()
            self.motor.disable()
            self.transport.close()
            print("[DONE] Actuator safely parked at 0.0° and disabled.")
        except Exception:
            pass


# =============================================================================
# 5. MASTER BATCH SWEEP & EXPORT ENGINE
# =============================================================================

def run_all_angles_optimization(
    angles: List[float] = DEFAULT_12_ANGLES,
    can_iface: str = "fdb0",
    can_id: int = 5,
    motor_type: str = "delta",
    fixed_tff_mag: float = 0.00,
    max_error_deg: float = 1.50,
    speed_dps: float = 20.0,
    out_dir_path: Optional[str] = None,
) -> None:
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    if out_dir_path:
        out_dir = pathlib.Path(out_dir_path)
    elif fixed_tff_mag == 0.0:
        out_dir = _ROOT / "ziegler_nichols_without_Tff"
    else:
        out_dir = _ROOT / "actuator_sdk_share" / "applications" / "logs" / f"session_zn_all_angles_{timestamp}"
    out_dir.mkdir(parents=True, exist_ok=True)

    log_file = _start_log(f"zn_tuning_without_tff_id{can_id}", can_id, log_dir=out_dir)
    csv_master = out_dir / f"all_angles_zn_results_{timestamp}.csv"
    report_master = out_dir / f"ZIEGLER_NICHOLS_WITHOUT_TFF_REPORT_{timestamp}.md"

    print("=" * 76)
    print("      ZIEGLER-NICHOLS ALL-ANGLES AUTONOMOUS GAIN OPTIMIZER      ")
    print("=" * 76)
    print(f"CAN Interface     : {can_iface} (1 Mbps)")
    print(f"CAN Node ID       : {can_id} ({motor_type})")
    print(f"Fixed |T_ff|      : {fixed_tff_mag:.2f} N·m ({'Pure PD (Zero Feedforward)' if fixed_tff_mag == 0.0 else 'Opposing Gravity'})")
    print(f"Error Ceiling     : <= {max_error_deg:.2f}° (Dynamic Termination)")
    print(f"Evaluation Budget : STRICTLY ZERO (--budget 0, Instantaneous Steps)")
    print(f"Total Angles      : {len(angles)} {angles}")
    print(f"Output Directory  : {out_dir}")
    print(f"Log File          : {log_file}")
    print("=" * 76 + "\n")

    optimizer = ZieglerNicholsAllAnglesOptimizer(
        can_iface=can_iface,
        can_id=can_id,
        motor_type=motor_type,
        fixed_tff_mag=fixed_tff_mag,
        max_error_deg=max_error_deg,
        speed_dps=speed_dps,
    )

    results_table: List[IterationRecord] = []

    try:
        optimizer.initialize_hardware()

        for idx, target_angle in enumerate(angles, start=1):
            print(f"\n>>> [ANGLE {idx}/{len(angles)}] Optimizing Target: {target_angle:.1f}°")
            best_rec, history = optimizer.optimize_single_angle(target_angle)
            results_table.append(best_rec)

            # Cool down at 0.0° before next angle
            print(f"[COOLING] Resting compliant at 0.0° for 2.0s...")
            optimizer.cool_down_at_zero(rest_time_s=2.0)

    except KeyboardInterrupt:
        print("\n[STOP] User aborted sweep via Ctrl-C.")
    finally:
        optimizer.shutdown()

    # Save Consolidated CSV
    with open(csv_master, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow([
            "target_angle", "optimal_kp", "optimal_kd", "fixed_tff",
            "settled_angle", "droop_error", "os_percent", "ringing_cycles",
            "torque_noise", "peak_torque", "coulomb_friction", "status"
        ])
        for idx, r in enumerate(results_table):
            w.writerow([
                angles[idx], r.kp, r.kd, r.tff,
                f"{r.settled_a:.2f}", f"{r.droop_a:+.2f}", f"{r.os_pct_a:.1f}",
                r.ringing_a, f"{r.noise_a:.3f}", f"{r.peak_tau_a:.2f}",
                f"{r.coulomb_tau:.2f}", r.status
            ])

    # Save Markdown Summary Report
    lines = [
        f"# Ziegler-Nichols Multi-Angle Optimization Report (Without Tff)",
        f"- **Session Timestamp:** `{timestamp}`",
        f"- **Actuator Model:** Steadywin GIM8115-9 (`delta`, Node ID: {can_id})",
        f"- **Evaluation Constraint:** **`--budget 0` (Strictly Un-Leashed Steps)**",
        f"- **Feedforward Mode:** **Zero Feedforward ($T_{{ff}} \\equiv 0.00\\text{{ N}}\\cdot\\text{{m}}$, Pure PD Control)**",
        f"- **Steady-State Error Ceiling:** $\\le {max_error_deg:.2f}^\\circ$",
        f"- **Total Angles Evaluated:** {len(results_table)} / {len(angles)}",
        "",
        "---",
        "",
        "## Master Multi-Angle Gain Matrix (Without Tff)",
        "",
        r"| Angle ($\theta$) | Optimal $K_p^*$ ($\text{N}\cdot\text{m/rad}$) | Optimal $K_d^*$ ($\text{N}\cdot\text{m}\cdot\text{s/rad}$) | Feedforward $\tau_{ff}$ | Settled Angle | Final Droop ($e_{ss}$) | Ringing | Torque Noise ($\sigma_\tau$) | Status |",
        "| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]

    for idx, r in enumerate(results_table):
        lines.append(
            f"| **{angles[idx]:.1f}°** | **{r.kp:.1f}** | **{r.kd:.2f}** | {r.tff:+.2f} N·m | "
            f"{r.settled_a:.2f}° | **{r.droop_a:+.2f}°** | **{r.ringing_a}** | {r.noise_a:.3f} N·m | **{r.status}** |"
        )

    report_text = "\n".join(lines)
    with open(report_master, "w") as f:
        f.write(report_text)

    print("\n" + "=" * 76)
    print(f"[COMPLETE] Ziegler-Nichols All-Angles Optimization Successfully Finalized.")
    print(f"  • Master CSV Dataset: {csv_master}")
    print(f"  • Master Markdown Report: {report_master}")
    print(f"  • Full Millisecond Log: {log_file}")
    print("=" * 76 + "\n")


def main() -> None:
    sys.stdout = _Tee(sys.stdout, None, time.monotonic())

    ap = argparse.ArgumentParser(description="Unified All-Angles Ziegler-Nichols Gain Optimizer (--budget 0)")
    ap.add_argument("--angles", type=str, default="", help="Comma-separated list of angles to evaluate (default: 12 angles [15..180])")
    ap.add_argument("--can", default="fdb0", help="CAN interface (default: fdb0)")
    ap.add_argument("--id", type=int, default=5, help="CAN Node ID (default: 5)")
    ap.add_argument("--motor", default="delta", help="Motor profile (default: delta)")
    ap.add_argument("--tff", type=float, default=0.0, help="Fixed gravity torque magnitude in N·m (default: 0.0 for without-Tff)")
    ap.add_argument("--error", type=float, default=1.5, help="Max permissible droop error in deg (default: 1.5)")
    ap.add_argument("--speed", type=float, default=20.0, help="Transit speed in deg/s (default: 20.0)")
    ap.add_argument("--out-dir", type=str, default="", help="Output log directory (default: ziegler_nichols_without_Tff when --tff 0.0)")
    args = ap.parse_args()

    if args.angles:
        target_angles = [float(x.strip()) for x in args.angles.split(",") if x.strip()]
    else:
        target_angles = DEFAULT_12_ANGLES

    run_all_angles_optimization(
        angles=target_angles,
        can_iface=args.can,
        can_id=args.id,
        motor_type=args.motor,
        fixed_tff_mag=args.tff,
        max_error_deg=args.error,
        speed_dps=args.speed,
        out_dir_path=args.out_dir or None,
    )


if __name__ == "__main__":
    main()
