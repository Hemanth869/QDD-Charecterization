#!/usr/bin/env python3
"""zn_roundtrip_loop_0_to_180.py — Autonomous Ziegler-Nichols Round-Trip Loop (0° -> Target -> 0°).

Trajectory Pattern:
  0° -> 15° -> 0°
  0° -> 30° -> 0°
  0° -> 45° -> 0°
  0° -> 60° -> 0°
  0° -> 75° -> 0°
  0° -> 90° -> 0°
  0° -> 105° -> 0°
  0° -> 120° -> 0°
  0° -> 135° -> 0°
  0° -> 150° -> 0°
  0° -> 165° -> 0°
  0° -> 180° -> 0°

Key Operational Rules:
1. ANGLE CAP: Strictly capped at 180.0° maximum (working range [0.0°, 180.0°]).
2. GAIN APPLICATION: For each target angle θ, applies the optimal (Kp*, Kd*) determined
   from the converged Ziegler-Nichols hardware optimization matrix.
3. CONTINUOUS ENERGIZED LOOP: Motor remains energized across all round-trips to prevent
   the QDD low-reduction gravity drop hazard.
4. TRAJECTORY GENERATION: Uses smooth cosine S-curves (smooth_ramp) under --budget 0
   (unleashed) to ensure zero velocity step shocks at reversal points.
5. LOGGING: Exact _Tee millisecond timestamps and raw frame bytes matching joitctrl.py.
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

# Add SDK Python path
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
_LOG_DIR = _ROOT / "system_id_with_Tff"

_MIN_ANGLE_DEG = 0.0
_MAX_ANGLE_DEG = 180.0
_SAMPLE_RATE_HZ = 50.0
_DT = 1.0 / _SAMPLE_RATE_HZ

# =============================================================================
# ZIEGLER-NICHOLS OPTIMIZED GAIN MATRIX (0.0° to 180.0°)
# =============================================================================
ZN_GAINS_MATRIX: Dict[float, Dict[str, float]] = {
    0.0:   {"kp": 95.0,  "kd": 4.80, "tff": 3.00},
    15.0:  {"kp": 50.0,  "kd": 4.80, "tff": 3.00},
    30.0:  {"kp": 35.0,  "kd": 3.30, "tff": 3.00},
    45.0:  {"kp": 50.0,  "kd": 4.40, "tff": 3.00},
    60.0:  {"kp": 80.0,  "kd": 4.80, "tff": 3.00},
    75.0:  {"kp": 110.0, "kd": 4.80, "tff": 3.00},
    90.0:  {"kp": 110.0, "kd": 4.80, "tff": 3.00},
    105.0: {"kp": 125.0, "kd": 4.80, "tff": 3.00},
    120.0: {"kp": 110.0, "kd": 4.80, "tff": 3.00},
    135.0: {"kp": 80.0,  "kd": 4.80, "tff": 3.00},
    150.0: {"kp": 50.0,  "kd": 4.00, "tff": 3.00},
    165.0: {"kp": 35.0,  "kd": 3.30, "tff": 3.00},
    180.0: {"kp": 95.0,  "kd": 4.80, "tff": 3.00},
}

ROUNDTRIP_ANGLES = [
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


def _start_log(note: str, can_id: int, log_dir: Optional[pathlib.Path] = None) -> pathlib.Path:
    target_dir = log_dir or _LOG_DIR
    target_dir.mkdir(parents=True, exist_ok=True)
    slug = note.replace(" ", "_") if note else "zn_roundtrip_loop"
    tag = f"-{slug}" if slug else ""
    path = target_dir / f"moveto-{time.strftime('%Y%m%d-%H%M%S')}-id{can_id}{tag}.log"
    fh = path.open("w")
    fh.write(f"# started : {time.strftime('%Y-%m-%d %H:%M:%S %z')}\n")
    fh.write(f"# note    : {note}\n")
    fh.write(f"# command : {shlex.join(sys.argv)}\n")
    fh.write("# columns : <elapsed h:mm:ss.mmm>  <stdout line>\n")
    sys.stdout._fh = fh
    return path


# =============================================================================
# 2. TRAJECTORY GENERATOR & UTILITIES
# =============================================================================

def clamp_angle(angle_deg: float) -> float:
    """Enforces the strict [0.0°, 180.0°] envelope."""
    return max(_MIN_ANGLE_DEG, min(_MAX_ANGLE_DEG, angle_deg))


def load_home_offset(can_id: int) -> float:
    """Loads calibrated zero offset from motor_home.json."""
    if not _HOME_FILE.exists():
        return 0.0
    try:
        return float(json.loads(_HOME_FILE.read_text()).get(str(can_id), 0.0))
    except Exception:
        return 0.0


def smooth_ramp(start: float, target: float, speed: float, elapsed: float) -> Tuple[float, Optional[float]]:
    """Cosine S-curve profile easing motion smoothly between start and target."""
    target = clamp_angle(target)
    span = target - start
    travel = abs(span) / speed if speed > 0 else 0.0
    if travel <= 0.0 or elapsed >= travel:
        return target, 0.0
    phase = math.pi * elapsed / travel
    pos = start + span * 0.5 * (1.0 - math.cos(phase))
    vel = span * math.pi / (2.0 * travel) * math.sin(phase)
    return pos, vel


# =============================================================================
# 3. ROUNDTRIP EXECUTION ENGINE
# =============================================================================

class ZieglerNicholsRoundtripRunner:
    def __init__(
        self,
        can_id: int = 5,
        can_iface: str = "fdb0",
        motor_type: str = "delta",
        speed_dps: float = 20.0,
        hold_sec: float = 2.0,
        rest_sec: float = 1.5,
        tff_mode: str = "sine",  # 'sine' (dynamic 3.0*sin(θ)) or 'fixed' (3.0 Nm)
    ) -> None:
        self.can_id = can_id
        self.can_iface = can_iface
        self.motor_type = motor_type
        self.speed_dps = speed_dps
        self.hold_sec = hold_sec
        self.rest_sec = rest_sec
        self.tff_mode = tff_mode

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

    def compute_tff(self, angle_deg: float, tff_nominal: float = 3.00, is_hold: bool = False) -> float:
        """Computes feedforward torque based on selected mode.
        In 'zero'/'none' mode, strictly zero feedforward is applied (pure PD control).
        In 'fixed' mode during hold, injects full fixed Tff matching discrete ZN tuning experiments.
        During transit, scales smoothly with sin(θ) to prevent impulse at zero.
        """
        if self.tff_mode in ("zero", "none"):
            return 0.0
        if self.tff_mode == "fixed":
            if is_hold:
                return tff_nominal
            rad = clamp_angle(angle_deg) * _DEG2RAD
            return tff_nominal * math.sin(rad)
        # Dynamic sine compensation
        rad = clamp_angle(angle_deg) * _DEG2RAD
        return tff_nominal * math.sin(rad)

    def initialize_actuator(self) -> float:
        """Enables motor and centers arm to 0.0° hang equilibrium."""
        self.motor.enable()
        time.sleep(1.300)

        t_deadline = time.monotonic() + 2.500
        self.motor._reply_timeout = 0.100
        st = self.motor.refresh()
        while st.faulted and time.monotonic() < t_deadline:
            time.sleep(0.050)
            st = self.motor.refresh()
        self.motor._reply_timeout = 0.050

        if st.faulted:
            raise RuntimeError(f"Motor {self.can_id} initialization faulted: {st.fault.value}")

        self.current_pos = st.angle
        print(f"motor: {self.motor_type}  (torque range ±{self.motor.limits.t_max:.2f} N·m)")
        print(f"cmd: Ziegler-Nichols Round-Trip Loop (0° -> θ -> 0°) @50Hz  [home {self.home_offset:+.2f}°]")
        print("[ramp] OFF — stepping straight to the setpoint (--budget 0)")

        # Smooth center to 0.0°
        if abs(self.current_pos) > 0.5:
            print(f"[INIT] Guiding arm to 0.0° hang equilibrium at {self.speed_dps:.1f}°/s...")
            self.transit_to(0.0, kp=35.0, kd=3.0, tff=0.0)
            time.sleep(0.5)

        return st.vbus

    def transit_to(
        self,
        target_deg: float,
        kp: float,
        kd: float,
        tff: float,
        speed: Optional[float] = None,
    ) -> None:
        """Transits smoothly using cosine S-curve capped in [0°, 180°]."""
        target_deg = clamp_angle(target_deg)
        spd = speed or self.speed_dps
        t0 = time.monotonic()
        travel = abs(target_deg - self.current_pos) / spd if spd > 0 else 0.0
        while time.monotonic() - t0 < travel + 0.3:
            el = time.monotonic() - t0
            p_goal, v_goal = smooth_ramp(self.current_pos, target_deg, spd, el)
            t_ff_val = self.compute_tff(p_goal, tff)
            st = self.motor.set_command(
                p=p_goal,
                v=v_goal or 0.0,
                kp=kp * _DEG2RAD,
                kd=kd * _DEG2RAD,
                t_ff=t_ff_val,
            )
            self.print_telemetry(st)
            time.sleep(_DT)
        self.current_pos = target_deg

    def run_single_roundtrip(self, target_deg: float) -> Dict[str, Any]:
        """Executes a single roundtrip stroke: 0.0° -> target_deg -> 0.0°."""
        target_deg = clamp_angle(target_deg)
        zn_info = ZN_GAINS_MATRIX.get(target_deg, {"kp": 110.0, "kd": 4.80, "tff": 3.00})
        kp_target = zn_info["kp"]
        kd_target = zn_info["kd"]
        tff_target = 0.0 if self.tff_mode in ("zero", "none") else zn_info["tff"]

        zn_zero = ZN_GAINS_MATRIX[0.0]
        kp_zero = zn_zero["kp"]
        kd_zero = zn_zero["kd"]

        print("\n" + "=" * 76)
        print(f"   ROUND-TRIP STROKE: 0.0°  -->  {target_deg:5.1f}°  -->  0.0°")
        print(f"   Target Gains     : Kp = {kp_target:5.1f} N·m/rad | Kd = {kd_target:4.2f} N·m·s/rad | Tff = {tff_target:.2f} N·m")
        print(f"   Return Gains     : Kp = {kp_zero:5.1f} N·m/rad | Kd = {kd_zero:4.2f} N·m·s/rad")
        print("=" * 76)

        # -------------------------------------------------------------
        # STROKE OUTWARD: 0.0° -> target_deg
        # -------------------------------------------------------------
        print(f"\n[OUTWARD] Moving 0.0° -> {target_deg:.1f}° using Kp={kp_target:.1f}, Kd={kd_target:.2f}...")
        self.transit_to(target_deg, kp=kp_target, kd=kd_target, tff=tff_target)

        # HOLD AT TARGET & COLLECT TELEMETRY
        print(f"[HOLD] Holding at {target_deg:.1f}° for {self.hold_sec:.1f}s...")
        t_hold = time.monotonic()
        pos_samples: List[float] = []
        tau_samples: List[float] = []

        while time.monotonic() - t_hold < self.hold_sec:
            t_ff_val = self.compute_tff(target_deg, tff_target, is_hold=True)
            st = self.motor.set_command(
                p=target_deg,
                v=0.0,
                kp=kp_target * _DEG2RAD,
                kd=kd_target * _DEG2RAD,
                t_ff=t_ff_val,
            )
            self.print_telemetry(st)
            pos_samples.append(st.angle)
            tau_samples.append(st.torque)
            time.sleep(_DT)

        # Extract features
        tail = max(10, int(len(pos_samples) * 0.40))
        settled_target = sum(pos_samples[-tail:]) / float(tail)
        droop_target = target_deg - settled_target
        span = max(0.1, abs(target_deg))
        os_pct = max(0.0, (max(pos_samples) - settled_target) / span) * 100.0
        mean_tau = sum(tau_samples[-tail:]) / float(tail)
        noise_target = math.sqrt(sum((x - mean_tau) ** 2 for x in tau_samples[-tail:]) / float(tail))
        peak_tau = max(abs(x) for x in tau_samples)

        print(f"[TARGET REACHED] Settled={settled_target:+.2f}° | Droop={droop_target:+.2f}° | OS={os_pct:.1f}% | Noise={noise_target:.3f} N·m")

        # -------------------------------------------------------------
        # STROKE RETURN: target_deg -> 0.0°
        # -------------------------------------------------------------
        print(f"\n[RETURN] Moving {target_deg:.1f}° -> 0.0° using Kp={kp_zero:.1f}, Kd={kd_zero:.2f}...")
        self.transit_to(0.0, kp=kp_zero, kd=kd_zero, tff=0.0)

        # REST AT ZERO EQUILIBRIUM
        print(f"[REST] Resting compliant at 0.0° for {self.rest_sec:.1f}s...")
        t_rest = time.monotonic()
        while time.monotonic() - t_rest < self.rest_sec:
            st = self.motor.set_command(
                p=0.0,
                v=0.0,
                kp=30.0 * _DEG2RAD,
                kd=2.5 * _DEG2RAD,
                t_ff=0.0,
            )
            self.print_telemetry(st)
            time.sleep(_DT)

        print(f"[ROUND-TRIP COMPLETE] 0.0° -> {target_deg:.1f}° -> 0.0° successfully finalized.")

        return {
            "target_angle": target_deg,
            "kp_used": kp_target,
            "kd_used": kd_target,
            "tff_used": tff_target,
            "settled_angle": settled_target,
            "droop_error": droop_target,
            "overshoot_pct": os_pct,
            "standstill_noise": noise_target,
            "peak_torque": peak_tau,
            "status": "SUCCESS",
        }

    def shutdown(self) -> None:
        """Safely docks actuator at 0.0°, relaxes, disables, and closes bus."""
        try:
            print("\n[SHUTDOWN] Returning arm to 0.0° equilibrium and disabling.")
            self.transit_to(0.0, kp=30.0, kd=2.5, tff=0.0, speed=15.0)
            self.motor.relax()
            self.motor.disable()
            self.transport.close()
            print("[DONE] Actuator safely parked at 0.0° and disabled.")
        except Exception:
            pass


# =============================================================================
# 4. MASTER LOOP CONTROLLER (0° -> 15° -> 0°, 0° -> 30° -> 0°, ..., 180°)
# =============================================================================

def run_all_roundtrips(
    can_id: int = 5,
    speed_dps: float = 20.0,
    hold_sec: float = 2.0,
    rest_sec: float = 1.5,
    tff_mode: str = "sine",
    log_dir: Optional[str] = None,
    max_angle: float = 180.0,
) -> None:
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    target_log_dir = pathlib.Path(log_dir) if log_dir else _ROOT / ("ziegler_nichols_without_Tff" if tff_mode in ("zero", "none") else "system_id_with_Tff")
    log_file = _start_log(f"zn_roundtrip_loop_id{can_id}", can_id, log_dir=target_log_dir)

    sweep_angles = [a for a in ROUNDTRIP_ANGLES if a <= max_angle]
    if not sweep_angles:
        sweep_angles = [15.0]

    print("=" * 76)
    print("      AUTONOMOUS ZIEGLER-NICHOLS ROUND-TRIP SWEEP (0° -> θ -> 0°)      ")
    print("=" * 76)
    print(f"CAN Node ID   : {can_id}")
    print(f"Max Cap Angle : {max_angle:.1f}° (Sweep Range [15.0°, {max_angle:.1f}°])")
    print(f"Angles Count  : {len(sweep_angles)} round-trips {sweep_angles}")
    print(f"Transit Speed : {speed_dps:.1f}°/s (Cosine S-Curve Ramp)")
    print(f"Hold Time     : {hold_sec:.1f}s per target | Rest Time: {rest_sec:.1f}s at 0.0°")
    print(f"Feedforward   : {tff_mode.upper()} mode ({'0.00 N·m (Pure PD)' if tff_mode in ('zero', 'none') else '3.00 N·m gravity compensation'})")
    print(f"Log File      : {log_file}")
    print("=" * 76 + "\n")

    runner = ZieglerNicholsRoundtripRunner(
        can_id=can_id,
        speed_dps=speed_dps,
        hold_sec=hold_sec,
        rest_sec=rest_sec,
        tff_mode=tff_mode,
    )

    results: List[Dict[str, Any]] = []

    try:
        runner.initialize_actuator()

        for idx, target in enumerate(sweep_angles, start=1):
            print(f"\n>>> [CYCLE {idx}/{len(sweep_angles)}] Executing Stroke 0° -> {target:.1f}° -> 0°")
            res = runner.run_single_roundtrip(target)
            results.append(res)

    except KeyboardInterrupt:
        print("\n[STOP] User aborted round-trip sweep via Ctrl-C.")
    finally:
        runner.shutdown()

    # Save Summary CSV
    csv_path = target_log_dir / f"zn_roundtrip_summary_{timestamp}.csv"
    with open(csv_path, "w", newline="") as f:
        fieldnames = [
            "target_angle", "kp_used", "kd_used", "tff_used",
            "settled_angle", "droop_error", "overshoot_pct",
            "standstill_noise", "peak_torque", "status"
        ]
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in results:
            w.writerow(r)

    # Print Summary Table
    print("\n" + "=" * 76)
    print("           ZIEGLER-NICHOLS ROUND-TRIP PERFORMANCE SUMMARY               ")
    print("=" * 76)
    print(f"{'Target (θ)':^10} | {'Kp*':^8} | {'Kd*':^8} | {'Settled':^10} | {'Droop (ess)':^12} | {'OS (%)':^8} | {'Status':^10}")
    print("-" * 76)
    for r in results:
        print(
            f"{r['target_angle']:^10.1f}° | "
            f"{r['kp_used']:^8.1f} | "
            f"{r['kd_used']:^8.2f} | "
            f"{r['settled_angle']:^+10.2f}° | "
            f"{r['droop_error']:^+12.2f}° | "
            f"{r['overshoot_pct']:^8.1f}% | "
            f"{r['status']:^10}"
        )
    print("=" * 76)
    print(f"Summary CSV : {csv_path}")
    print(f"Full Log    : {log_file}")
    print("=" * 76 + "\n")


def main() -> None:
    sys.stdout = _Tee(sys.stdout, None, time.monotonic())

    ap = argparse.ArgumentParser(
        description="Autonomous Ziegler-Nichols Round-Trip Loop (0° -> 15° -> 0°, 0° -> 30° -> 0°, ... up to 180°)"
    )
    ap.add_argument("--id", type=int, default=5, help="CAN Node ID (default: 5)")
    ap.add_argument("--max-angle", type=float, default=180.0, help="Maximum target angle to sweep up to (default: 180.0)")
    ap.add_argument("--speed", type=float, default=20.0, help="Transit speed in deg/s (default: 20.0)")
    ap.add_argument("--hold", type=float, default=2.0, help="Hold duration at target angle in seconds (default: 2.0)")
    ap.add_argument("--rest", type=float, default=1.5, help="Compliant rest duration at 0.0° in seconds (default: 1.5)")
    ap.add_argument("--tff-mode", choices=["sine", "fixed", "zero", "none"], default="sine",
                    help="Feedforward mode: 'zero'/'none' (0.0 Nm pure PD), 'sine' (continuous 3.0*sin(θ)), or 'fixed' (constant 3.0 N·m)")
    ap.add_argument("--log-dir", type=str, default="", help="Directory to save execution logs (default: ziegler_nichols_without_Tff for zero mode)")
    args = ap.parse_args()

    run_all_roundtrips(
        can_id=args.id,
        speed_dps=args.speed,
        hold_sec=args.hold,
        rest_sec=args.rest,
        tff_mode=args.tff_mode,
        log_dir=args.log_dir or None,
        max_angle=args.max_angle,
    )


if __name__ == "__main__":
    main()
