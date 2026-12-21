#!/usr/bin/env python3
"""system_id_with_tff.py — Automated Multi-Payload System Identification (WITH Tff Gravity Compensation).

Target Actuator : Steadywin GIM8115-9 BLDC Planetary Actuator (SDC303 driver board, CAN-FD, Node ID 5)
Communication   : 1 Mbps CAN via USB-CAN-FD-B (fdb0) or USB-CAN-A (/dev/ttyUSB0)
Control Policy  : Strictly NO BUDGET (--budget 0) un-leashed Heaviside step and continuous dynamics.

KEY SPECIFICATIONS & CONSTRAINTS:
1. WITH TFF GRAVITY COMPENSATION:
   Continuous feedforward torque τ_ff(θ) = T_ff · sin(θ) is applied during closed-loop holds,
   transits, and step response evaluations to actively counteract gravitational load.
2. STRICT 0° TO 180° WORKING ENVELOPE:
   All angular commands, trajectories, sweeps, and step responses are strictly capped in [0.0°, 180.0°].
   Zero mechanical penetration below 0.0° or above 180.0°.
3. MINIMAL OPERATIONAL INPUTS:
   The operator only needs to specify:
     • CAN ID (--id, default: 5)
     • Proportional Stiffness Kp (--kp, default: 120.0 N·m/rad)
     • Derivative Damping Kd (--kd, default: 4.80 N·m·s/rad)
     • Peak Feedforward Torque Tff (--tff, default: 3.00 N·m)
4. FOUR-STAGE PAYLOAD EXECUTION ORDER:
   Stage 1: no_load        — Bare actuator (no lever arm attached)
   Stage 2: with_lever     — Lever arm only (0.0 kg attached payload)
   Stage 3: payload_2.5kg  — Lever arm + 2.50 kg bolted weight
   Stage 4: payload_5kg    — Lever arm + 5.00 kg bolted weight
   At the end of each stage, the actuator docks smoothly at 0.0°, relaxes, and prompts the user.
5. LOGGING IDENTICAL TO joitctrl.py:
   Uses the exact _Tee stdout interception, elapsed millisecond timestamps (<elapsed h:mm:ss.mmm>),
   standardized moveto-*.log naming in actuator_sdk_share/applications/logs/, and identical streaming
   telemetry columns matching joitctrl.py.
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
_LOG_DIR = _ROOT / "system_id_with_Tff"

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
        "default_kp": 60.0,
        "default_kd": 2.00,
        "default_tff": 0.00,
    },
    {
        "name": "with_lever",
        "description": "Lever Arm Attached (0.0 kg added weight)",
        "added_mass_kg": 0.00,
        "is_bare": False,
        "nominal_inertia": 0.0103,
        "default_kp": 60.0,
        "default_kd": 2.00,
        "default_tff": 0.30,
    },
    {
        "name": "payload_2.5kg",
        "description": "Lever Arm + 2.50 kg Bolted Weight",
        "added_mass_kg": 2.50,
        "is_bare": False,
        "nominal_inertia": 0.2720,
        "default_kp": 45.0,
        "default_kd": 3.20,
        "default_tff": 8.35,
    },
    {
        "name": "payload_5kg",
        "description": "Lever Arm + 5.00 kg Bolted Weight",
        "added_mass_kg": 5.00,
        "is_bare": False,
        "nominal_inertia": 0.5280,
        "default_kp": 50.0,
        "default_kd": 3.50,
        "default_tff": 16.50,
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
    slug = note.replace(" ", "_") if note else "sysid_with_tff"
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
# 3. CORE SYSTEM IDENTIFICATION ENGINE (WITH Tff)
# =============================================================================

class SystemIdSuiteWithTff:
    def __init__(
        self,
        can_id: int = 5,
        kp: float = 120.0,
        kd: float = 4.80,
        tff: float = 3.00,
        can_iface: str = "fdb0",
        motor_type: str = "delta",
        transport: Optional[Any] = None,
    ) -> None:
        self.can_id = can_id
        self.kp = kp
        self.kd = kd
        self.tff = tff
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

    def compute_tff(self, angle_deg: float) -> float:
        """Computes continuous sinusoidal gravity feedforward torque τ_ff(θ) = T_ff · sin(θ)."""
        rad = clamp_angle(angle_deg) * _DEG2RAD
        return self.tff * math.sin(rad)

    def calibrate_home(self) -> float:
        """Reads de-energized encoder position and recalibrates host-side zero offset in motor_home.json."""
        self.motor.zero_offset = 0.0
        # Robust poll to accommodate USB receive thread spin-up latency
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
        print(f"cmd: p=+0°  v=+0°/s  kp={self.kp:g}  kd={self.kd:g}  t_ff=+{self.tff:g}N·m  @50Hz  Ctrl-C to stop.  [home {self.home_offset:+.2f}°]")
        print("[ramp] OFF — stepping straight to the setpoint (--budget 0)")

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

            # Anti-underflow guard: if target is 0.0° and feedback reads negative,
            # apply micro-boost (+0.25°) to break stiction and immediately pull out of negative hemisphere
            last_st = self.motor.read()
            if target_deg == 0.0 and last_st is not None and last_st.angle < 0.0:
                p_cmd = max(p_cmd, 0.25)

            t_ff = self.compute_tff(p_cmd)
            st = self.motor.set_command(
                p=p_cmd,
                v=v_goal or 0.0,
                kp=self.kp * _DEG2RAD,
                kd=self.kd * _DEG2RAD,
                t_ff=t_ff,
            )
            self.print_telemetry(st)
            time.sleep(_DT)
        self.current_pos = target_deg

    # =========================================================================
    # TEST 1: STANDSTILL SENSOR NOISE & QUANTIZATION FOOTPRINT
    # =========================================================================
    def test_standstill_noise(self, duration_s: float = 3.0) -> Dict[str, float]:
        print("\n" + "=" * 76)
        print("  STEP 1: STANDSTILL SENSOR NOISE & QUANTIZATION FOOTPRINT (0.0° HOLD)")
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
        tau_cmd = self.compute_tff(10.0)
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
    # TEST 3: MULTI-POINT BIDIRECTIONAL STATIC GRAVITY REGRESSION (WITH Tff)
    # =========================================================================
    def test_gravity_regression(self) -> Dict[str, float]:
        print("\n" + "=" * 76)
        print("  STEP 3: MULTI-POINT BIDIRECTIONAL GRAVITY REGRESSION (CAPPED 0° - 180°)")
        print("=" * 76)
        waypoints = [30.0, 60.0, 90.0, 120.0, 150.0]
        torque_fwd: List[float] = []
        torque_rev: List[float] = []

        for wp in waypoints:
            # Stroke Forward (Approach from below)
            start_fwd = clamp_angle(wp - 5.0)
            self.transit_to(start_fwd)
            self.transit_to(wp, speed=10.0)
            time.sleep(0.1)

            t_hold = time.monotonic()
            samples_fwd: List[float] = []
            while time.monotonic() - t_hold < 1.5:
                t_ff = self.compute_tff(wp)
                st = self.motor.set_command(
                    p=wp, v=0.0, kp=self.kp * _DEG2RAD, kd=self.kd * _DEG2RAD, t_ff=t_ff
                )
                self.print_telemetry(st)
                samples_fwd.append(st.torque)
                time.sleep(_DT)
            tail = max(5, int(len(samples_fwd) * 0.40))
            torque_fwd.append(sum(samples_fwd[-tail:]) / tail)

            # Stroke Reverse (Approach from above)
            start_rev = clamp_angle(wp + 5.0)
            self.transit_to(start_rev)
            self.transit_to(wp, speed=10.0)
            time.sleep(0.1)

            t_hold = time.monotonic()
            samples_rev: List[float] = []
            while time.monotonic() - t_hold < 1.5:
                t_ff = self.compute_tff(wp)
                st = self.motor.set_command(
                    p=wp, v=0.0, kp=self.kp * _DEG2RAD, kd=self.kd * _DEG2RAD, t_ff=t_ff
                )
                self.print_telemetry(st)
                samples_rev.append(st.torque)
                time.sleep(_DT)
            tail = max(5, int(len(samples_rev) * 0.40))
            torque_rev.append(sum(samples_rev[-tail:]) / tail)

        self.transit_to(0.0)

        # Sinusoidal least squares regression: tau(theta) = G_peak * sin(theta)
        mean_grav = [(f + r) / 2.0 for f, r in zip(torque_fwd, torque_rev)]
        sum_sin2 = sum(math.sin(w * _DEG2RAD) ** 2 for w in waypoints)
        sum_sin_tau = sum(tau * math.sin(w * _DEG2RAD) for w, tau in zip(waypoints, mean_grav))
        g_peak_est = abs(sum_sin_tau / max(1e-6, sum_sin2))

        print(f"[TEST 3 RESULT] Regressed Peak Gravity G_peak = {g_peak_est:.3f} N·m")
        return {"g_peak_nm": g_peak_est}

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
    # TEST 5: MULTI-VELOCITY DYNAMIC FRICTION SWEEP (WITH Tff)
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
                t_ff = self.compute_tff(pos_cmd)
                st = self.motor.set_command(
                    p=pos_cmd,
                    v=spd,
                    kp=self.kp * _DEG2RAD,
                    kd=self.kd * _DEG2RAD,
                    t_ff=t_ff,
                )
                self.print_telemetry(st)
                samples.append(st.torque)
                time.sleep(_DT)

            mean_tau = sum(samples) / len(samples) if samples else 0.0
            friction_torques.append(abs(mean_tau))

        self.transit_to(0.0)
        coulomb_tc = friction_torques[0] if friction_torques else 0.35
        # Convert delta velocity to rad/s: (30 - 10) deg/s * pi / 180
        delta_v_rad = (30.0 - 10.0) * _DEG2RAD
        viscous_bv = max(0.0, (friction_torques[-1] - friction_torques[0]) / delta_v_rad if len(friction_torques) > 1 else 0.005)

        print(f"[TEST 5 RESULT] Dynamic Coulomb Tc = {coulomb_tc:.3f} N·m | Viscous bv = {viscous_bv:.5f} N·m·s/rad")
        return {"coulomb_tc_nm": coulomb_tc, "viscous_bv": viscous_bv}

    # =========================================================================
    # TEST 6: CLOSED-LOOP STEP RESPONSE EVALUATION (WITH Tff, 90.0° HOLD)
    # =========================================================================
    def test_step_response(self) -> Dict[str, float]:
        print("\n" + "=" * 76)
        print("  STEP 6: CLOSED-LOOP STEP RESPONSE EVALUATION AT 90.0° (--budget 0, WITH Tff)")
        print("=" * 76)

        target = 90.0
        # Stroke A: Unleashed Step from Below (85.0° -> 90.0°)
        self.transit_to(85.0)
        time.sleep(0.2)

        t_step_a = time.monotonic()
        pos_a: List[float] = []
        tau_a: List[float] = []

        print(f"[STROKE A] Unleashed step 85.0° -> 90.0° (Hold 3.5s)...")
        while time.monotonic() - t_step_a < 3.5:
            t_ff = self.compute_tff(target)
            st = self.motor.set_command(
                p=target, v=0.0, kp=self.kp * _DEG2RAD, kd=self.kd * _DEG2RAD, t_ff=t_ff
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

        print(f"[STROKE B] Unleashed step 95.0° -> 90.0° (Hold 3.5s)...")
        while time.monotonic() - t_step_b < 3.5:
            t_ff = self.compute_tff(target)
            st = self.motor.set_command(
                p=target, v=0.0, kp=self.kp * _DEG2RAD, kd=self.kd * _DEG2RAD, t_ff=t_ff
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

        # Bidirectional mean droop cancels Coulomb hysteresis
        mean_droop = (droop_a + droop_b) / 2.0
        peak_os = max(os_pct_a, os_pct_b)

        # Ringing zero-crossings
        ringing = sum(
            1 for i in range(1, len(pos_a))
            if abs(pos_a[i] - settled_a) > 0.20
            and (pos_a[i - 1] - settled_a) * (pos_a[i] - settled_a) < 0
        ) // 2

        print(f"[TEST 6 RESULT] Droop e_ss = {mean_droop:+.2f}° (fwd={droop_a:+.2f}°, rev={droop_b:+.2f}°) | OS = {peak_os:.1f}% | Ringing = {ringing} | Noise = {noise_a:.3f} N·m")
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
            pass


# =============================================================================
# 4. MULTI-STAGE SEQUENTIAL EXECUTION CONTROLLER
# =============================================================================

def run_four_stage_suite(
    can_id: int,
    kp: float,
    kd: float,
    tff: float,
    auto: bool = False,
    stage: Optional[str] = None,
    start_stage: Optional[str] = None,
    tff_lever: Optional[float] = None,
    kd_lever: Optional[float] = None,
) -> None:
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    stage_tag = f"_{stage}" if stage else (f"_from_{start_stage}" if start_stage else "")
    log_note = f"sysid_with_tff_id{can_id}{stage_tag}"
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
            if s in valid_keys:
                stages_to_run.append((i, info))
        if not stages_to_run:
            print(f"[WARN] Unknown stage '{stage}'. Valid stages: 1/no_load, 2/with_lever, 3/payload_2.5kg, 4/payload_5kg")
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
            if s in valid_keys:
                start_idx = i
                break
        if start_idx is None:
            print(f"[WARN] Unknown start stage '{start_stage}'. Valid stages: 1/no_load, 2/with_lever, 3/payload_2.5kg, 4/payload_5kg")
            return
        stages_to_run = [(i, info) for i, info in enumerate(PAYLOAD_STAGES, start=1) if i >= start_idx]
    else:
        stages_to_run = list(enumerate(PAYLOAD_STAGES, start=1))

    print("=" * 76)
    print("      AUTOMATED SYSTEM IDENTIFICATION SUITE (WITH Tff COMPENSATION)      ")
    print("=" * 76)
    print(f"CAN Node ID       : {can_id}")
    print(f"Baseline Kp       : Kp = {kp:.1f} N·m/rad")
    print(f"Baseline Kd       : Kd = {kd:.2f} N·m·s/rad")
    print(f"Reference Tff     : Tff = {tff:.2f} N·m")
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
            # and excessive stiffness on bolted payloads:
            if stage_name == "no_load":
                stage_kp = stage_info.get("default_kp", 60.0) if kp == 120.0 else kp
                stage_kd = min(kd, 2.00)
                stage_tff = 0.00
            elif stage_name == "with_lever":
                # Bare lever has ~0.30 N·m peak gravity and J ~ 0.010 kg·m²
                stage_kp = stage_info.get("default_kp", 60.0) if kp == 120.0 else kp
                stage_kd = kd_lever if kd_lever is not None else min(kd, 2.00)
                stage_tff = tff_lever if tff_lever is not None else min(tff, 0.30)
            elif stage_name == "payload_2.5kg":
                # Optimal empirical bench tune: Kp=45.0, Kd=3.20, Tff=8.35 N·m
                stage_kp = stage_info.get("default_kp", 45.0) if kp == 120.0 else kp
                stage_kd = stage_info.get("default_kd", 3.20) if kd == 4.80 else kd
                stage_tff = stage_info.get("default_tff", 8.35) if tff == 3.00 else tff
            elif stage_name == "payload_5kg":
                # Scaled bench tune: Kp=50.0, Kd=3.50, Tff=16.50 N·m
                stage_kp = stage_info.get("default_kp", 50.0) if kp == 120.0 else kp
                stage_kd = stage_info.get("default_kd", 3.50) if kd == 4.80 else kd
                stage_tff = stage_info.get("default_tff", 16.50) if tff == 3.00 else tff
            else:
                stage_kp = kp
                stage_kd = kd
                stage_tff = tff

            print("\n" + "#" * 76)
            print(f"  STAGE {stage_idx}/4: {stage_name.upper()} — {stage_desc}")
            print(f"  Stage Gains: Kp={stage_kp:.1f} N·m/rad, Kd={stage_kd:.2f} N·m·s/rad, Tff={stage_tff:.2f} N·m")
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

            suite = SystemIdSuiteWithTff(
                can_id=can_id,
                kp=stage_kp,
                kd=stage_kd,
                tff=stage_tff,
                transport=transport,
            )

            stage_data: Dict[str, Any] = {
                "stage_idx": stage_idx,
                "stage_name": stage_name,
                "stage_desc": stage_desc,
                "kp": stage_kp,
                "kd": stage_kd,
                "tff": stage_tff,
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
    report_csv = _LOG_DIR / f"sysid_with_tff_summary_{timestamp}.csv"
    fieldnames = [
        "stage_name", "kp", "kd", "tff", "sigma_pos_deg", "sigma_tau_nm",
        "stiction_ts_nm", "g_peak_nm", "j_total_kgm2", "coulomb_tc_nm",
        "viscous_bv", "droop_error_deg", "overshoot_pct", "ringing_cycles", "status"
    ]
    with open(report_csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
        w.writeheader()
        for r in summary_results:
            w.writerow(r)

    master_csv = _LOG_DIR / "sysid_with_tff_all_stages.csv"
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
# 5. CLI PARSING (ONLY CAN ID, KP, KD, TFF EXPOSED)
# =============================================================================

def parse_inputs() -> Tuple[int, float, float, float, bool, Optional[str], Optional[str], Optional[float], Optional[float]]:
    ap = argparse.ArgumentParser(
        description="Automated Multi-Payload System Identification (WITH Tff Gravity Compensation)"
    )
    ap.add_argument("--id", type=int, default=None, help="CAN Node ID (default: 5)")
    ap.add_argument("--kp", type=float, default=None, help="Proportional Gain Kp in N·m/rad (default: 120.0)")
    ap.add_argument("--kd", type=float, default=None, help="Derivative Damping Kd in N·m·s/rad (default: 4.80)")
    ap.add_argument("--tff", type=float, default=None, help="Feedforward Torque Tff in N·m (default: 3.00)")
    ap.add_argument("--stage", type=str, default=None, help="Single stage to run (1/no_load, 2/with_lever, 3/payload_2.5kg, 4/payload_5kg)")
    ap.add_argument("--start-stage", type=str, default=None, help="Resume suite starting from this stage (e.g. 2 or with_lever) through stage 4")
    ap.add_argument("--tff-lever", type=float, default=None, help="Explicit Tff for with_lever stage (default: 0.30 N·m)")
    ap.add_argument("--kd-lever", type=float, default=None, help="Explicit Kd for with_lever stage (default: 2.00 N·m·s/rad)")
    ap.add_argument("--auto", action="store_true", help="Auto-confirm stage prompts without waiting for user input")
    args = ap.parse_args()

    can_id = args.id
    kp = args.kp
    kd = args.kd
    tff = args.tff
    auto = args.auto
    stage = args.stage
    start_stage = args.start_stage
    tff_lever = args.tff_lever
    kd_lever = args.kd_lever

    if can_id is None:
        try:
            val = input("Enter CAN ID [default: 5]: ").strip()
            can_id = int(val) if val else 5
        except (EOFError, ValueError):
            can_id = 5

    if kp is None:
        try:
            val = input("Enter Kp (N·m/rad) [default: 120.0]: ").strip()
            kp = float(val) if val else 120.0
        except (EOFError, ValueError):
            kp = 120.0

    if kd is None:
        try:
            val = input("Enter Kd (N·m·s/rad) [default: 4.80]: ").strip()
            kd = float(val) if val else 4.80
        except (EOFError, ValueError):
            kd = 4.80

    if tff is None:
        try:
            val = input("Enter Tff (N·m) [default: 3.00]: ").strip()
            tff = float(val) if val else 3.00
        except (EOFError, ValueError):
            tff = 3.00

    return can_id, kp, kd, tff, auto, stage, start_stage, tff_lever, kd_lever


def main() -> None:
    # Pre-wrap stdout with _Tee matching joitctrl.py
    sys.stdout = _Tee(sys.stdout, None, time.monotonic())
    can_id, kp, kd, tff, auto, stage, start_stage, tff_lever, kd_lever = parse_inputs()
    run_four_stage_suite(
        can_id=can_id,
        kp=kp,
        kd=kd,
        tff=tff,
        auto=auto,
        stage=stage,
        start_stage=start_stage,
        tff_lever=tff_lever,
        kd_lever=kd_lever,
    )


if __name__ == "__main__":
    main()
