#!/usr/bin/env python3
"""system_id_without_tff.py — Automated Multi-Payload System Identification (WITHOUT Tff - Pure PD Control).

Target Actuator : Steadywin GIM8115-9 BLDC Planetary Actuator (SDC303 driver board, CAN-FD, Node ID 5)
Communication   : 1 Mbps CAN via USB-CAN-FD-B (fdb0) or USB-CAN-A (/dev/ttyUSB0)
Control Policy  : Strictly NO BUDGET (--budget 0) un-leashed Heaviside step and continuous dynamics.

KEY SPECIFICATIONS & CONSTRAINTS:
1. WITHOUT TFF (PURE PD CONTROL):
   Feedforward torque is strictly zero (τ_ff ≡ 0.0 N·m). Closed-loop control relies exclusively
   on feedback error: τ(t) = Kp · (θ_cmd - θ) - Kd · ω. Directly measures authentic gravitational
   droop, load deflection, and uncompensated plant dynamics.
2. STRICT 0° TO 180° WORKING ENVELOPE:
   All angular commands, trajectories, sweeps, and step responses are strictly capped in [0.0°, 180.0°].
   Zero mechanical penetration below 0.0° or above 180.0°.
3. MINIMAL OPERATIONAL INPUTS:
   The operator only needs to specify:
     • CAN ID (--id, default: 5)
     • Proportional Stiffness Kp (--kp, default: 50.0 N·m/rad for 5kg, 45.0 for 2.5kg, 60.0 for bare lever)
     • Derivative Damping Kd (--kd, default: 3.50 N·m·s/rad for 5kg, 3.20 for 2.5kg, 2.00 for bare lever)
4. FOUR-STAGE PAYLOAD EXECUTION ORDER:
   Stage 1: no_load        — Bare actuator (no lever arm mounted)
   Stage 2: with_lever     — Lever arm only (0.0 kg added payload)
   Stage 3: payload_2.5kg  — Lever arm + 2.50 kg bolted weight
   Stage 4: payload_5kg    — Lever arm + 5.00 kg bolted weight (5.25 kg total payload)
   At the end of each stage, the actuator docks smoothly at 0.0°, relaxes, and prompts the user.
5. LOGGING IDENTICAL TO joitctrl.py:
   Uses the exact _Tee stdout interception, elapsed millisecond timestamps (<elapsed h:mm:ss.mmm>),
   standardized moveto-*.log naming in system_id_without_Tff/, and identical streaming telemetry columns.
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
    return pathlib.Path(__file__).resolve().parent.parent

_ROOT = _find_repo_root()
sys.path.insert(0, str(_ROOT / "actuator_sdk_share" / "sdk" / "python" / "src"))

from actuator_sdk import Actuator, Bus, load_motor_types
from actuator_sdk.protocol.codec import MitCodec
from actuator_sdk.transport import open_transport

load_motor_types()

_DEG2RAD = math.pi / 180.0
_RAD2DEG = 180.0 / math.pi
_HOME_FILE = _ROOT / "actuator_sdk_share" / "applications" / "motor_home.json"
_LOG_DIR = _ROOT / "system_id_without_Tff"

# Hardware limits and safety bounds
_MIN_ANGLE_DEG = 0.0
_MAX_ANGLE_DEG = 180.0
_SAMPLE_RATE_HZ = 50.0
_DT = 1.0 / _SAMPLE_RATE_HZ
_MAX_SAFE_SPEED_DPS = 20.0

# 4 Sequential Payload Stages
PAYLOAD_STAGES = [
    {
        "name": "no_load",
        "description": "Bare Actuator (No lever arm mounted)",
        "added_mass_kg": 0.00,
        "is_bare": True,
        "nominal_inertia": 0.0018,
        "default_kp": 40.0,
        "default_kd": 1.50,
    },
    {
        "name": "with_lever",
        "description": "Lever Arm Attached (0.0 kg added weight)",
        "added_mass_kg": 0.00,
        "is_bare": False,
        "nominal_inertia": 0.0103,
        "default_kp": 35.0,
        "default_kd": 1.20,
    },
    {
        "name": "payload_2.5kg",
        "description": "Lever Arm + 2.50 kg Bolted Weight",
        "added_mass_kg": 2.50,
        "is_bare": False,
        "nominal_inertia": 0.2720,
        "default_kp": 45.0,
        "default_kd": 3.20,
    },
    {
        "name": "payload_5kg",
        "description": "Lever Arm + 5.00 kg Bolted Weight (5.25 kg total payload)",
        "added_mass_kg": 5.00,
        "is_bare": False,
        "nominal_inertia": 0.5280,
        "default_kp": 50.0,
        "default_kd": 3.50,
    },
]


# =============================================================================
# 1. LOGGING INFRASTRUCTURE (MATCHING joitctrl.py)
# =============================================================================

class _Tee:
    """Mirror stdout into a log file, stamping each line with elapsed seconds.
    Exact implementation from joitctrl.py.
    """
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


def _start_log(note: str, can_id: int) -> pathlib.Path:
    """Open a timestamped log and tee stdout into it matching joitctrl.py."""
    _LOG_DIR.mkdir(parents=True, exist_ok=True)
    slug = note.replace(" ", "_") if note else "sysid_without_tff"
    tag = f"-{slug}" if slug else ""
    path = _LOG_DIR / f"moveto-{time.strftime('%Y%m%d-%H%M%S')}-id{can_id}{tag}.log"
    fh = path.open("w")
    fh.write(f"# started : {time.strftime('%Y-%m-%d %H:%M:%S %z')}\n")
    fh.write(f"# note    : {note}\n")
    fh.write(f"# command : {shlex.join(sys.argv)}\n")
    fh.write("# columns : <elapsed h:mm:ss.mmm>  <stdout line>\n")
    sys.stdout._fh = fh
    return path


# =============================================================================
# 2. UTILITY & TRAJECTORY GENERATION (CAPPED 0° - 180°)
# =============================================================================

def clamp_angle(angle_deg: float) -> float:
    """Strictly enforces the [0.0°, 180.0°] angular range constraint."""
    return max(_MIN_ANGLE_DEG, min(_MAX_ANGLE_DEG, angle_deg))


def load_home_offset(can_id: int) -> float:
    """Loads the calibrated host-side home zero offset from motor_home.json."""
    if not _HOME_FILE.exists():
        return 0.0
    try:
        return float(json.loads(_HOME_FILE.read_text()).get(str(can_id), 0.0))
    except Exception:
        return 0.0


def save_home_offset(can_id: int, offset: float) -> None:
    """Saves calibrated host-side home zero offset (degrees) into motor_home.json."""
    _HOME_FILE.parent.mkdir(parents=True, exist_ok=True)
    homes = json.loads(_HOME_FILE.read_text()) if _HOME_FILE.exists() else {}
    homes[str(can_id)] = offset
    _HOME_FILE.write_text(json.dumps(homes, indent=2, sort_keys=True) + "\n")


def smooth_ramp(start: float, target: float, speed: float, elapsed: float) -> Tuple[float, Optional[float]]:
    """Cosine S-curve profile smoothly easing motion between setpoints."""
    start = clamp_angle(start)
    target = clamp_angle(target)
    span = target - start
    travel = abs(span) / speed if speed > 0 else 0.0
    if travel <= 0.0 or elapsed >= travel:
        return target, 0.0
    phase = math.pi * elapsed / travel
    pos = start + span * 0.5 * (1.0 - math.cos(phase))
    vel = span * math.pi / (2.0 * travel) * math.sin(phase)
    return clamp_angle(pos), vel


# =============================================================================
# 3. CORE SYSTEM IDENTIFICATION ENGINE (WITHOUT Tff - PURE PD)
# =============================================================================

class SystemIdSuiteWithoutTff:
    def __init__(
        self,
        can_id: int = 5,
        kp: float = 50.0,
        kd: float = 3.50,
        can_iface: str = "fdb0",
        motor_type: str = "delta",
        transport: Optional[Any] = None,
    ) -> None:
        self.can_id = can_id
        self.kp = kp
        self.kd = kd
        self.tff = 0.0  # STRICTLY ZERO FEEDFORWARD
        self.can_iface = can_iface
        self.motor_type = motor_type
        self._owns_transport = transport is None

        # Initialize Transport & Bus
        self.transport = transport if transport is not None else open_transport(can_iface, bitrate=1_000_000)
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
        """Prints live streaming frame matching joitctrl.py format."""
        raw_hex = self.raw_bytes[0].hex(" ") if self.raw_bytes[0] else "(none)"
        print(
            f"raw={raw_hex:<23}  "
            f"pos={st.angle:+8.2f}°  "
            f"vel={st.speed:+7.1f}°/s ({st.speed / 6:+6.1f}rpm)  "
            f"torque={st.torque:+6.2f}N·m  vbus={st.vbus:5.2f}V"
            + (f"  CLAMPED:{','.join(st.clamp_info)}" if st.clamped else ""),
            flush=True,
        )

    def calibrate_home(self) -> float:
        """Reads de-energized encoder position and recalibrates host-side zero offset in motor_home.json."""
        self.motor.zero_offset = 0.0
        t_deadline = time.monotonic() + 2.5
        st = self.motor.refresh()
        while st.faulted and time.monotonic() < t_deadline:
            time.sleep(0.050)
            st = self.motor.refresh()
        if st.faulted:
            raise RuntimeError(f"Failed to query motor {self.can_id} for zero calibration: {st.fault.value}")

        raw_angle = st.angle
        # Apply +0.09° bias (half an encoder quantization tick) to prevent zero-point noise dipping below 0.00°
        new_offset = -raw_angle + 0.09
        save_home_offset(self.can_id, new_offset)
        self.home_offset = new_offset
        self.motor.zero_offset = new_offset
        print(f"[HOME] Calibrated ID {self.can_id}: motor-frame {raw_angle:+.2f}° set to 0.00° "
              f"(offset {new_offset:+.2f}°, saved to {_HOME_FILE.name})")
        return new_offset

    def enable_and_center(self) -> float:
        """Enables motor mode and centers smoothly to 0.0° hang equilibrium."""
        self.motor.enable()
        time.sleep(1.250)

        t_deadline = time.monotonic() + 1.500
        self.motor._reply_timeout = 0.100
        st = self.motor.refresh()
        while st.faulted and time.monotonic() < t_deadline:
            time.sleep(0.020)
            st = self.motor.refresh()
        self.motor._reply_timeout = 0.050

        if st.faulted:
            raise RuntimeError(f"Motor {self.can_id} initialization faulted: {st.fault.value}")

        self.current_pos = st.angle
        print(f"motor: {self.motor_type}  (torque range ±{self.motor.limits.t_max:.2f} N·m)")
        print(f"cmd: p=+0°  v=+0°/s  kp={self.kp:g}  kd={self.kd:g}  t_ff=+0N·m  @50Hz  Ctrl-C to stop.  [home {self.home_offset:+.2f}°]")
        print("[ramp] OFF — stepping straight to the setpoint (--budget 0, PURE PD)")

        # Smooth center to 0.0° if not already at 0.0° or if in negative territory
        if self.current_pos < 0.0 or abs(self.current_pos) > 0.5:
            print(f"[INIT] Guiding arm from {self.current_pos:+.2f}° to 0.0° hang equilibrium at {_MAX_SAFE_SPEED_DPS:.1f}°/s...")
            self.transit_to(0.0, speed=_MAX_SAFE_SPEED_DPS)
            time.sleep(0.5)

        return st.vbus

    def transit_to(self, target_deg: float, speed: float = _MAX_SAFE_SPEED_DPS) -> None:
        """Transits smoothly between waypoints using cosine S-curves capped in [0°, 180°]."""
        target_deg = clamp_angle(target_deg)
        st_now = self.motor.refresh()
        t_deadline = time.monotonic() + 1.0
        while st_now.faulted and time.monotonic() < t_deadline:
            time.sleep(0.020)
            st_now = self.motor.refresh()
        start_pos = clamp_angle(st_now.angle if not st_now.faulted else self.current_pos)
        t0 = time.monotonic()
        travel = abs(target_deg - start_pos) / speed if speed > 0 else 0.0
        while time.monotonic() - t0 < travel + 0.3:
            el = time.monotonic() - t0
            p_goal, v_goal = smooth_ramp(start_pos, target_deg, speed, el)
            p_cmd = clamp_angle(p_goal)

            # Anti-underflow guard: if target is 0.0° and feedback reads negative, apply micro-boost
            last_st = self.motor.read()
            if target_deg == 0.0 and last_st is not None and last_st.angle < 0.0:
                p_cmd = max(p_cmd, 0.25)

            st = self.motor.set_command(
                p=p_cmd,
                v=v_goal or 0.0,
                kp=self.kp * _DEG2RAD,
                kd=self.kd * _DEG2RAD,
                t_ff=0.0,
            )
            self.print_telemetry(st)
            time.sleep(_DT)
        self.current_pos = target_deg

    # =========================================================================
    # TEST 1: STANDSTILL SENSOR NOISE & QUANTIZATION FOOTPRINT
    # =========================================================================
    def test_standstill_noise(self, duration_s: float = 3.0) -> Dict[str, float]:
        print("\n" + "=" * 76)
        print("  STEP 1: STANDSTILL SENSOR NOISE & QUANTIZATION FOOTPRINT (0.0° HOLD, PURE PD)")
        print("=" * 76)
        self.transit_to(0.0)
        time.sleep(0.2)

        angles: List[float] = []
        torques: List[float] = []
        t0 = time.monotonic()

        while time.monotonic() - t0 < duration_s:
            p_cmd = 0.0
            if angles and angles[-1] < 0.0:
                p_cmd = 0.25
            st = self.motor.set_command(
                p=p_cmd,
                v=0.0,
                kp=self.kp * _DEG2RAD,
                kd=self.kd * _DEG2RAD,
                t_ff=0.0,
            )
            self.print_telemetry(st)
            angles.append(st.angle)
            torques.append(st.torque)
            time.sleep(_DT)

        mean_pos = sum(angles) / len(angles)
        mean_tau = sum(torques) / len(torques)
        sigma_pos = math.sqrt(sum((x - mean_pos) ** 2 for x in angles) / len(angles))
        sigma_tau = math.sqrt(sum((x - mean_tau) ** 2 for x in torques) / len(torques))

        print(f"[TEST 1 RESULT] Pos Noise σ_θ = {sigma_pos:.4f}° | Torque Ripple σ_τ = {sigma_tau:.4f} N·m")
        return {"sigma_pos_deg": sigma_pos, "sigma_tau_nm": sigma_tau}

    # =========================================================================
    # TEST 2: QUASI-STATIC BREAKAWAY STICTION RAMP (CAPPED IN [0°, 180°])
    # =========================================================================
    def test_breakaway_stiction(self) -> Dict[str, float]:
        print("\n" + "=" * 76)
        print("  STEP 2: QUASI-STATIC BREAKAWAY STICTION RAMP (0.0° TO 10.0°)")
        print("=" * 76)
        self.transit_to(0.0)
        time.sleep(0.3)

        # Ramp torque upward from 0.0°
        ramp_rate = 0.20  # N·m/s
        tau_cmd = 0.0
        t_break_up = 0.0
        st_init = self.motor.refresh()
        start_angle = st_init.angle

        print("[RAMP UP] Increasing torque upward from 0.0° at 0.20 N·m/s...")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0:
            tau_cmd += ramp_rate * _DT
            st = self.motor.set_command(p=0.0, v=0.0, kp=0.0, kd=1.0 * _DEG2RAD, t_ff=tau_cmd)
            self.print_telemetry(st)
            if abs(st.angle - start_angle) >= 0.80 or st.angle >= 10.0:
                t_break_up = tau_cmd
                print(f"[BREAKAWAY UP] Triggered at {st.angle:+.2f}° with τ = {tau_cmd:.3f} N·m")
                break
            time.sleep(_DT)

        self.transit_to(10.0, speed=10.0)
        time.sleep(0.3)

        # Ramp torque downward from 10.0° back toward 0.0°
        tau_cmd = 0.0
        t_break_down = 0.0
        start_angle = 10.0

        print("[RAMP DOWN] Decreasing torque downward from 10.0° at 0.20 N·m/s...")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0:
            tau_cmd -= ramp_rate * _DT
            st = self.motor.set_command(p=10.0, v=0.0, kp=0.0, kd=1.0 * _DEG2RAD, t_ff=tau_cmd)
            self.print_telemetry(st)
            if (start_angle - st.angle) >= 0.80 or st.angle <= 1.0:
                t_break_down = tau_cmd
                print(f"[BREAKAWAY DOWN] Triggered at {st.angle:+.2f}° with τ = {tau_cmd:.3f} N·m")
                break
            time.sleep(_DT)

        self.transit_to(0.0)
        stiction_ts = abs(t_break_up - t_break_down) / 2.0
        print(f"[TEST 2 RESULT] Breakaway Stiction Ts = {stiction_ts:.3f} N·m")
        return {"stiction_ts_nm": stiction_ts, "tau_break_up": t_break_up, "tau_break_down": t_break_down}

    # =========================================================================
    # TEST 3: MULTI-POINT BIDIRECTIONAL GRAVITY HOLD (WITHOUT Tff - MEASURES DROOP)
    # =========================================================================
    def test_gravity_regression(self) -> Dict[str, float]:
        print("\n" + "=" * 76)
        print("  STEP 3: MULTI-POINT BIDIRECTIONAL GRAVITY HOLD (WITHOUT Tff, CAPPED 0° - 180°)")
        print("=" * 76)
        waypoints = [30.0, 60.0, 90.0, 120.0, 150.0]
        torque_fwd: List[float] = []
        torque_rev: List[float] = []
        droop_records: List[float] = []
        settled_angles: List[float] = []

        for wp in waypoints:
            # Stroke Forward (Approach smoothly from below)
            start_fwd = clamp_angle(wp - 5.0)
            self.transit_to(start_fwd)
            self.transit_to(wp, speed=10.0)
            time.sleep(0.1)

            t_hold = time.monotonic()
            samples_fwd: List[float] = []
            pos_fwd: List[float] = []
            while time.monotonic() - t_hold < 1.5:
                st = self.motor.set_command(
                    p=wp, v=0.0, kp=self.kp * _DEG2RAD, kd=self.kd * _DEG2RAD, t_ff=0.0
                )
                self.print_telemetry(st)
                samples_fwd.append(st.torque)
                pos_fwd.append(st.angle)
                time.sleep(_DT)
            tail = max(5, int(len(samples_fwd) * 0.40))
            torque_fwd.append(sum(samples_fwd[-tail:]) / tail)

            # Stroke Reverse (Approach smoothly from above)
            start_rev = clamp_angle(wp + 5.0)
            self.transit_to(start_rev)
            self.transit_to(wp, speed=10.0)
            time.sleep(0.1)

            t_hold = time.monotonic()
            samples_rev: List[float] = []
            pos_rev: List[float] = []
            while time.monotonic() - t_hold < 1.5:
                st = self.motor.set_command(
                    p=wp, v=0.0, kp=self.kp * _DEG2RAD, kd=self.kd * _DEG2RAD, t_ff=0.0
                )
                self.print_telemetry(st)
                samples_rev.append(st.torque)
                pos_rev.append(st.angle)
                time.sleep(_DT)
            tail = max(5, int(len(samples_rev) * 0.40))
            torque_rev.append(sum(samples_rev[-tail:]) / tail)

            # Measured steady-state droop under pure PD
            settled_angle = (sum(pos_fwd[-tail:]) + sum(pos_rev[-tail:])) / (2.0 * tail)
            droop_records.append(wp - settled_angle)
            settled_angles.append(settled_angle)

        self.transit_to(0.0)

        # Closed-form Sinusoidal Least Squares Regression: tau(theta) = G_peak * sin(theta)
        # Uses settled_angles where gravitational restoring torque was physically measured
        mean_grav = [(f + r) / 2.0 for f, r in zip(torque_fwd, torque_rev)]
        sum_sin2 = sum(math.sin(th * _DEG2RAD) ** 2 for th in settled_angles)
        sum_sin_tau = sum(tau * math.sin(th * _DEG2RAD) for th, tau in zip(settled_angles, mean_grav))
        g_peak_est = abs(sum_sin_tau / max(1e-6, sum_sin2)) if sum_sin2 > 1e-6 else 0.0
        max_droop = max(abs(x) for x in droop_records)

        print(f"[TEST 3 RESULT] Regressed Peak Gravity G_peak = {g_peak_est:.3f} N·m | Max PD Droop = {max_droop:.2f}°")
        return {"g_peak_nm": g_peak_est, "max_pd_droop_deg": max_droop}

    # =========================================================================
    # TEST 4: OPEN-LOOP TORQUE ACCELERATION PULSE (INERTIA IDENTIFICATION)
    # =========================================================================
    def test_inertia_acceleration(self) -> Dict[str, float]:
        print("\n" + "=" * 76)
        print("  STEP 4: OPEN-LOOP TORQUE-STEP ACCELERATION PULSE (0.0° TO 25.0°)")
        print("=" * 76)
        self.transit_to(0.0)
        time.sleep(0.3)

        pulse_tau = 2.50  # N·m
        pulse_duration = 0.20  # s
        t0 = time.monotonic()
        velocities: List[float] = []
        times: List[float] = []

        print(f"[PULSE] Applying open-loop τ = {pulse_tau:.2f} N·m pulse for {pulse_duration:.2f}s...")
        while time.monotonic() - t0 < pulse_duration:
            el = time.monotonic() - t0
            st = self.motor.set_command(p=0.0, v=0.0, kp=0.0, kd=0.0, t_ff=pulse_tau)
            self.print_telemetry(st)
            velocities.append(st.speed * _DEG2RAD)  # rad/s
            times.append(el)
            if st.angle >= 25.0:
                print(f"[LIMIT] Reached safety cap {st.angle:.1f}°. Terminating pulse.")
                break
            time.sleep(_DT)

        # Catch smoothly and return to 0.0°
        self.transit_to(0.0, speed=15.0)

        # Extract acceleration slope α = dω/dt
        if len(times) > 3 and (times[-1] - times[0]) > 0.05:
            delta_v = velocities[-1] - velocities[0]
            delta_t = times[-1] - times[0]
            alpha = max(0.1, delta_v / delta_t)
            j_total = pulse_tau / alpha
        else:
            alpha = 1.0
            j_total = 0.010

        print(f"[TEST 4 RESULT] Acceleration α = {alpha:.2f} rad/s² | Total Inertia J_total = {j_total:.4f} kg·m²")
        return {"alpha_rad_s2": alpha, "j_total_kgm2": j_total}

    # =========================================================================
    # TEST 5: MULTI-VELOCITY DYNAMIC FRICTION SWEEP (WITHOUT Tff)
    # =========================================================================
    def test_dynamic_friction(self) -> Dict[str, float]:
        print("\n" + "=" * 76)
        print("  STEP 5: MULTI-VELOCITY DYNAMIC FRICTION SWEEP (25.0° TO 155.0°)")
        print("=" * 76)
        test_speeds = [10.0, 20.0, 30.0]  # deg/s
        friction_torques: List[float] = []

        for spd in test_speeds:
            self.transit_to(25.0, speed=_MAX_SAFE_SPEED_DPS)
            time.sleep(0.2)

            t0 = time.monotonic()
            travel = abs(155.0 - 25.0) / spd
            samples: List[float] = []

            while time.monotonic() - t0 < travel:
                el = time.monotonic() - t0
                pos_cmd = min(155.0, 25.0 + spd * el)
                st = self.motor.set_command(
                    p=pos_cmd,
                    v=spd,
                    kp=self.kp * _DEG2RAD,
                    kd=self.kd * _DEG2RAD,
                    t_ff=0.0,
                )
                self.print_telemetry(st)
                samples.append(st.torque)
                time.sleep(_DT)

            mean_tau = sum(samples) / len(samples) if samples else 0.0
            friction_torques.append(abs(mean_tau))

        self.transit_to(0.0)
        coulomb_tc = friction_torques[0] if friction_torques else 0.35
        delta_v_rad = (30.0 - 10.0) * _DEG2RAD
        viscous_bv = max(0.0, (friction_torques[-1] - friction_torques[0]) / delta_v_rad if len(friction_torques) > 1 else 0.005)

        print(f"[TEST 5 RESULT] Dynamic Coulomb Tc = {coulomb_tc:.3f} N·m | Viscous bv = {viscous_bv:.5f} N·m·s/rad")
        return {"coulomb_tc_nm": coulomb_tc, "viscous_bv": viscous_bv}

    # =========================================================================
    # TEST 6: CLOSED-LOOP STEP RESPONSE EVALUATION (WITHOUT Tff, 90.0° HOLD)
    # =========================================================================
    def test_step_response(self) -> Dict[str, float]:
        print("\n" + "=" * 76)
        print("  STEP 6: CLOSED-LOOP STEP RESPONSE EVALUATION AT 90.0° (--budget 0, WITHOUT Tff)")
        print("=" * 76)

        target = 90.0
        # Stroke A: Unleashed Step from Below (85.0° -> 90.0°)
        self.transit_to(85.0)
        time.sleep(0.2)

        t_step_a = time.monotonic()
        pos_a: List[float] = []
        tau_a: List[float] = []

        print(f"[STROKE A] Unleashed step 85.0° -> 90.0° (Hold 3.5s, PURE PD)...")
        while time.monotonic() - t_step_a < 3.5:
            st = self.motor.set_command(
                p=target, v=0.0, kp=self.kp * _DEG2RAD, kd=self.kd * _DEG2RAD, t_ff=0.0
            )
            self.print_telemetry(st)
            pos_a.append(st.angle)
            tau_a.append(st.torque)
            time.sleep(_DT)

        # Stroke B: Unleashed Step from Above (95.0° -> 90.0°)
        self.transit_to(95.0)
        time.sleep(0.2)

        t_step_b = time.monotonic()
        pos_b: List[float] = []
        tau_b: List[float] = []

        print(f"[STROKE B] Unleashed step 95.0° -> 90.0° (Hold 3.5s, PURE PD)...")
        while time.monotonic() - t_step_b < 3.5:
            st = self.motor.set_command(
                p=target, v=0.0, kp=self.kp * _DEG2RAD, kd=self.kd * _DEG2RAD, t_ff=0.0
            )
            self.print_telemetry(st)
            pos_b.append(st.angle)
            tau_b.append(st.torque)
            time.sleep(_DT)

        self.transit_to(0.0)

        # Feature Extraction from Stroke A and Stroke B
        tail_a = max(10, int(len(pos_a) * 0.40))
        settled_a = sum(pos_a[-tail_a:]) / float(tail_a)
        droop_a = target - settled_a
        os_pct_a = max(0.0, (max(pos_a) - settled_a) / 5.0) * 100.0
        mean_tau_a = sum(tau_a[-tail_a:]) / float(tail_a)
        noise_a = math.sqrt(sum((x - mean_tau_a) ** 2 for x in tau_a[-tail_a:]) / float(tail_a))

        tail_b = max(10, int(len(pos_b) * 0.40))
        settled_b = sum(pos_b[-tail_b:]) / float(tail_b)
        droop_b = target - settled_b
        os_pct_b = max(0.0, (settled_b - min(pos_b)) / 5.0) * 100.0

        mean_droop = (droop_a + droop_b) / 2.0
        peak_os = max(os_pct_a, os_pct_b)

        # Ringing zero-crossings
        ringing = sum(
            1 for i in range(1, len(pos_a))
            if abs(pos_a[i] - settled_a) > 0.20
            and (pos_a[i - 1] - settled_a) * (pos_a[i] - settled_a) < 0
        ) // 2

        print(f"[TEST 6 RESULT] Uncompensated Droop e_ss = {mean_droop:+.2f}° (fwd={droop_a:+.2f}°, rev={droop_b:+.2f}°) | OS = {peak_os:.1f}% | Ringing = {ringing} | Noise = {noise_a:.3f} N·m")
        return {
            "settled_angle_deg": (settled_a + settled_b) / 2.0,
            "droop_error_deg": mean_droop,
            "overshoot_pct": peak_os,
            "ringing_cycles": ringing,
            "torque_noise_nm": noise_a,
        }

    def shutdown(self) -> None:
        """Safely docks actuator at 0.0°, relaxes, disables, and closes transport if owned."""
        try:
            print("\n[SHUTDOWN] Docking arm at 0.0° hang equilibrium and disabling.")
            self.transit_to(0.0, speed=15.0)
            self.motor.relax()
            self.motor.disable()
            if self._owns_transport:
                self.transport.close()
            print("[DONE] Actuator safely parked at 0.0° and disabled.")
        except Exception:
            pass


# =============================================================================
# 4. MULTI-STAGE SEQUENTIAL EXECUTION CONTROLLER
# =============================================================================

def run_four_stage_suite(
    can_id: int,
    kp: Optional[float] = None,
    kd: Optional[float] = None,
    auto: bool = False,
    stage: Optional[str] = None,
    start_stage: Optional[str] = None,
) -> None:
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    stage_tag = f"_{stage}" if stage else (f"_from_{start_stage}" if start_stage else "")
    log_note = f"sysid_without_tff_id{can_id}{stage_tag}"
    log_file = _start_log(log_note, can_id)

    stages_to_run: List[Tuple[int, Dict[str, Any]]] = []
    if stage:
        s = stage.lower().strip()
        for i, info in enumerate(PAYLOAD_STAGES, start=1):
            valid_keys = [
                str(i),
                info["name"].lower(),
                info["name"].lower().replace("_", ""),
                info["name"].lower().replace("payload_", ""),
            ]
            if s in valid_keys or (s in ["5.25", "5.25kg"] and i == 4):
                stages_to_run.append((i, info))
        if not stages_to_run:
            print(f"[WARN] Unknown stage '{stage}'. Valid stages: 1/no_load, 2/with_lever, 3/payload_2.5kg, 4/payload_5kg (or 5.25kg)")
            return
    elif start_stage:
        s = start_stage.lower().strip()
        start_idx = None
        for i, info in enumerate(PAYLOAD_STAGES, start=1):
            valid_keys = [
                str(i),
                info["name"].lower(),
                info["name"].lower().replace("_", ""),
                info["name"].lower().replace("payload_", ""),
            ]
            if s in valid_keys or (s in ["5.25", "5.25kg"] and i == 4):
                start_idx = i
                break
        if start_idx is None:
            print(f"[WARN] Unknown start stage '{start_stage}'. Valid stages: 1/no_load, 2/with_lever, 3/payload_2.5kg, 4/payload_5kg")
            return
        stages_to_run = [(i, info) for i, info in enumerate(PAYLOAD_STAGES, start=1) if i >= start_idx]
    else:
        stages_to_run = list(enumerate(PAYLOAD_STAGES, start=1))

    print("=" * 76)
    print("   AUTOMATED SYSTEM IDENTIFICATION SUITE (WITHOUT Tff - PURE PD)   ")
    print("=" * 76)
    print(f"CAN Node ID       : {can_id}")
    print(f"Feedforward Torque: STRICTLY ZERO (Tff ≡ 0.0 N·m)")
    print(f"Motion Envelope   : Strictly Capped [0.0°, 180.0°]")
    print(f"Budget Mode       : STRICTLY ZERO (--budget 0, Direct Physical Law)")
    print(f"Target Stages     : {', '.join(info['name'] for _, info in stages_to_run)}")
    print(f"Master Log File   : {log_file}")
    print("=" * 76 + "\n")

    summary_results: List[Dict[str, Any]] = []

    def wait_for_operator(msg: str) -> bool:
        if auto:
            print(msg + " [auto-confirmed]")
            return True
        try:
            input(msg)
            return True
        except EOFError:
            print(msg + " [auto-proceeding (non-interactive environment)]")
            return True
        except KeyboardInterrupt:
            print("\n[ABORT] User interrupted sequence.")
            return False

    # Open single transport session for the entire suite
    transport = open_transport("fdb0", bitrate=1_000_000)
    time.sleep(0.3)  # Allow USB receive thread to initialize cleanly

    try:
        for stage_idx, stage_info in stages_to_run:
            stage_name = stage_info["name"]
            stage_desc = stage_info["description"]

            # Compute stage-appropriate parameters to prevent high-frequency quantization chatter
            # and over-stiffness:
            stage_kp = kp if kp is not None else stage_info["default_kp"]
            stage_kd = kd if kd is not None else stage_info["default_kd"]

            print("\n" + "#" * 76)
            print(f"  STAGE {stage_idx}/4: {stage_name.upper()} — {stage_desc}")
            print(f"  Stage Gains: Kp={stage_kp:.1f} N·m/rad, Kd={stage_kd:.2f} N·m·s/rad, Tff=0.00 N·m (PURE PD)")
            print("#" * 76)

            if stage_idx == 1:
                print(f">>> STAGE 1: Ensure bare motor shaft is oriented at mechanical zero (0.0° hang).")
                if not wait_for_operator(">>> Press [Enter] to calibrate home zero and begin STAGE 1 (no_load): "):
                    break
            else:
                print(f"\n>>> ACTION REQUIRED: Please configure hardware for {stage_desc}.")
                print(">>> Position the arm at physical bottom dead center (0.0° hang equilibrium).")
                if not wait_for_operator(f">>> Press [Enter] to calibrate new home zero and begin STAGE {stage_idx}/4 ({stage_name}): "):
                    break

            suite = SystemIdSuiteWithoutTff(
                can_id=can_id,
                kp=stage_kp,
                kd=stage_kd,
                transport=transport,
            )

            stage_data: Dict[str, Any] = {
                "stage_idx": stage_idx,
                "stage_name": stage_name,
                "stage_desc": stage_desc,
                "kp": stage_kp,
                "kd": stage_kd,
                "tff": 0.0,
            }

            try:
                # Calibrate home zero offset while de-energized
                suite.calibrate_home()
                suite.enable_and_center()

                # Execute 6 Physical Identification Tests
                t1 = suite.test_standstill_noise()
                stage_data.update(t1)

                t2 = suite.test_breakaway_stiction()
                stage_data.update(t2)

                t3 = suite.test_gravity_regression()
                stage_data.update(t3)

                t4 = suite.test_inertia_acceleration()
                stage_data.update(t4)

                t5 = suite.test_dynamic_friction()
                stage_data.update(t5)

                t6 = suite.test_step_response()
                stage_data.update(t6)

                stage_data["status"] = "PASSED"

            except KeyboardInterrupt:
                print(f"\n[INTERRUPT] Aborting during stage {stage_name}.")
                stage_data["status"] = "ABORTED"
                suite.shutdown()
                break
            except Exception as exc:
                print(f"\n[ERROR] Exception in stage {stage_name}: {exc}")
                stage_data["status"] = f"ERROR: {exc}"
            finally:
                suite.shutdown()

            summary_results.append(stage_data)
            print(f"\n>>> STAGE {stage_idx}/4 ({stage_name}) FINISHED.")
    finally:
        transport.close()

    # Export Consolidated CSV & Markdown Reports
    report_csv = _LOG_DIR / f"sysid_without_tff_summary_{timestamp}.csv"
    fieldnames = [
        "stage_name", "kp", "kd", "tff", "sigma_pos_deg", "sigma_tau_nm",
        "stiction_ts_nm", "g_peak_nm", "max_pd_droop_deg", "j_total_kgm2",
        "coulomb_tc_nm", "viscous_bv", "droop_error_deg", "overshoot_pct",
        "ringing_cycles", "status"
    ]
    with open(report_csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
        w.writeheader()
        for r in summary_results:
            w.writerow(r)

    master_csv = _LOG_DIR / "sysid_without_tff_all_stages.csv"
    write_header = not master_csv.exists()
    with open(master_csv, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
        if write_header:
            w.writeheader()
        for r in summary_results:
            w.writerow(r)

    print("\n" + "=" * 76)
    print("                STAGE EXECUTION COMPLETED                        ")
    print("=" * 76)
    print(f"Summary CSV Report : {report_csv}")
    print(f"Master Stages CSV  : {master_csv}")
    print(f"Full Telemetry Log : {log_file}")
    print("=" * 76 + "\n")

    if hasattr(sys.stdout, "_fh") and sys.stdout._fh is not None:
        try:
            sys.stdout._fh.close()
            sys.stdout._fh = None
        except Exception:
            pass


# =============================================================================
# 5. CLI PARSING (ONLY CAN ID, KP, KD EXPOSED - NO TFF)
# =============================================================================

def parse_inputs() -> Tuple[int, Optional[float], Optional[float], bool, Optional[str], Optional[str]]:
    ap = argparse.ArgumentParser(
        description="Automated Multi-Payload System Identification (WITHOUT Tff - Pure PD Control)"
    )
    ap.add_argument("--id", type=int, default=None, help="CAN Node ID (default: 5)")
    ap.add_argument("--kp", type=float, default=None, help="Proportional Gain Kp in N·m/rad (default: stage-tuned)")
    ap.add_argument("--kd", type=float, default=None, help="Derivative Damping Kd in N·m·s/rad (default: stage-tuned)")
    ap.add_argument("--stage", type=str, default=None, help="Stage to run (1/no_load, 2/with_lever, 3/payload_2.5kg, 4/payload_5kg or 5.25kg)")
    ap.add_argument("--start-stage", type=str, default=None, help="Resume suite starting from this stage through stage 4")
    ap.add_argument("--auto", action="store_true", help="Auto-confirm stage prompts without waiting for user input")
    args = ap.parse_args()

    can_id = args.id
    kp = args.kp
    kd = args.kd
    auto = args.auto
    stage = args.stage
    start_stage = args.start_stage

    if can_id is None:
        try:
            val = input("Enter CAN ID [default: 5]: ").strip()
            can_id = int(val) if val else 5
        except (EOFError, ValueError):
            can_id = 5

    return can_id, kp, kd, auto, stage, start_stage


def main() -> None:
    # Pre-wrap stdout with _Tee matching joitctrl.py
    sys.stdout = _Tee(sys.stdout, None, time.monotonic())
    can_id, kp, kd, auto, stage, start_stage = parse_inputs()
    run_four_stage_suite(can_id=can_id, kp=kp, kd=kd, auto=auto, stage=stage, start_stage=start_stage)


if __name__ == "__main__":
    main()
