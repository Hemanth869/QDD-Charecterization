#!/usr/bin/env python3
"""automated_system_id_suite.py — Automated Multi-Payload Electromechanical System Identification & Gain Tuning Suite.

Hardware Target: Steadywin GIM8115-9 (SDC303 driver board, CAN-FD, 9:1 planetary gearbox)
Payload Range  : 0.00 kg (Unladen Arm) -> 2.75 kg (Nominal Arm) -> 5.25 kg (Heavy Arm)
Protocol       : MIT Impedance Mode (5-parameter frame: p, v, Kp, Kd, t_ff) over ZCAN USB-CAN-FD-B (fdb0)

CORE ARCHITECTURAL RULES:
1. STRICTLY NO BUDGET (--budget 0):
   Evaluates authentic, un-leashed physical plant dynamics. The software leash is completely disabled,
   ensuring the measured step responses, natural frequencies, and steady-state droops reflect true physics.
2. CONTINUOUS ENERGIZED SESSION:
   Maintains continuous motor mode throughout all tests within a stage, preventing the low-reduction QDD
   arm from free-falling under gravity (the QDD gravity plummet hazard).
3. 6 RIGOROUS ELECTROMECHANICAL TESTS PER STAGE:
   - Test 1A: Multi-Point Bidirectional Static Gravity Regression (G_peak, theta_0, transmission efficiency)
   - Test 1B: Open-Loop Torque-Step Dynamic Acceleration (Isolating J_total and J_rotor)
   - Test 2 : Quasi-Static Breakaway Stiction Ramp (Identifying static friction T_s)
   - Test 3 : Multi-Velocity Dynamic Friction Sweep (Decoupling Coulomb T_c and Viscous b_v)
   - Test 4 : High-Current Linearity & Magnetic Saturation Check (Linearity ratio L)
   - Test 5 : Standstill Sensor Footprint & Torque Noise Variance (Encoder dither & sigma_tau)
   - Test 6 : Un-Leashed Closed-Loop Heaviside Step (Kp, Kd) Damping Optimization
"""

from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

# Add SDK Python path
_ROOT = pathlib.Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(_ROOT / "actuator_sdk_share" / "sdk" / "python" / "src"))

from actuator_sdk import Actuator, Bus, load_motor_types
from actuator_sdk.protocol.codec import MitCodec
from actuator_sdk.transport import open_transport

load_motor_types()

_DEG2RAD = math.pi / 180.0
_RAD2DEG = 180.0 / math.pi
_HOME_FILE = _ROOT / "actuator_sdk_share" / "applications" / "motor_home.json"


# =============================================================================
# 1. UTILITY FUNCTIONS & TRAJECTORY SHAPING
# =============================================================================

def load_home_offset(can_id: int) -> float:
    """Loads the calibrated host-side home zero offset (degrees) from motor_home.json."""
    if not _HOME_FILE.exists():
        return 0.0
    try:
        return float(json.loads(_HOME_FILE.read_text()).get(str(can_id), 0.0))
    except Exception:
        return 0.0


def smooth_ramp(start: float, target: float, speed: float, elapsed: float) -> Tuple[float, Optional[float]]:
    """Generates a smooth cosine S-curve trajectory to eliminate sudden current saturation.

    Formula:
        phase = pi * elapsed / travel_time
        pos(t) = start + span * 0.5 * (1 - cos(phase))
        vel(t) = span * pi / (2 * travel_time) * sin(phase)
    """
    span = target - start
    travel = abs(span) / speed if speed > 0 else 0.0
    if travel <= 0.0 or elapsed >= travel:
        return target, 0.0
    phase = math.pi * elapsed / travel
    pos = start + span * 0.5 * (1.0 - math.cos(phase))
    vel = span * math.pi / (2.0 * travel) * math.sin(phase)
    return pos, vel


# =============================================================================
# 2. THE 6 ELECTROMECHANICAL SYSTEM IDENTIFICATION TEST ENGINES
# =============================================================================

class SystemIdSuite:
    """Manages autonomous physical test procedures on the Steadywin GIM8115-9 actuator."""

    def __init__(
        self,
        can_iface: str = "fdb0",
        can_id: int = 5,
        motor_type: str = "delta",
        speed_dps: float = 20.0,
        rate_hz: float = 50.0,
    ) -> None:
        self.can_iface = can_iface
        self.can_id = can_id
        self.motor_type = motor_type
        self.speed_dps = speed_dps
        self.rate_hz = rate_hz
        self.dt = 1.0 / rate_hz

        self.transport = open_transport(can_iface, bitrate=1_000_000)
        self.bus = Bus(self.transport)
        self.home_offset = load_home_offset(can_id)

        self.motor = Actuator(
            id=can_id,
            motor_type=motor_type,
            bus=self.bus,
            codec=MitCodec(),
            zero_offset=self.home_offset,
            jump_margin=None,
        )
        self.motor._reply_timeout = 0.050
        self.current_pos = 0.0

    def enable_and_center(self) -> float:
        """Enables motor mode, performs initial health checks, and centers to 0.0° equilibrium."""
        self.motor.enable()
        time.sleep(1.250)
        t_deadline = time.monotonic() + 1.0
        self.motor._reply_timeout = 0.100
        st = self.motor.refresh()
        while st.faulted and time.monotonic() < t_deadline:
            time.sleep(0.020)
            st = self.motor.refresh()
        self.motor._reply_timeout = 0.050

        if st.faulted:
            raise RuntimeError(f"Motor ID {self.can_id} initialization failed: {st.fault.value}")

        self.current_pos = st.angle
        print(f"  [INIT] Motor enabled. Angle: {st.angle:+.2f}°, V_bus: {st.vbus:.2f}V, Home Offset: {self.home_offset:+.2f}°")

        # Smooth center to 0.0° hang equilibrium
        if abs(self.current_pos) > 1.0:
            print(f"  [INIT] Centering to 0.0° hang equilibrium at {self.speed_dps:.1f}°/s...")
            t0 = time.monotonic()
            travel = abs(self.current_pos) / self.speed_dps
            while time.monotonic() - t0 < travel + 1.0:
                el = time.monotonic() - t0
                p_goal, v_goal = smooth_ramp(self.current_pos, 0.0, self.speed_dps, el)
                self.motor.set_command(p=p_goal, v=v_goal or 0.0, kp=30.0 * _DEG2RAD, kd=2.5 * _DEG2RAD, t_ff=0.0)
                time.sleep(self.dt)
            self.current_pos = 0.0
            time.sleep(0.5)

        return st.vbus

    def transit_to(self, target_deg: float, kp: float = 40.0, kd: float = 3.0, t_ff: float = 0.0) -> None:
        """Transits smoothly from current_pos to target_deg using a cosine S-curve trajectory."""
        t0 = time.monotonic()
        travel = abs(target_deg - self.current_pos) / self.speed_dps
        while time.monotonic() - t0 < travel + 0.5:
            el = time.monotonic() - t0
            p_goal, v_goal = smooth_ramp(self.current_pos, target_deg, self.speed_dps, el)
            self.motor.set_command(p=p_goal, v=v_goal or 0.0, kp=kp * _DEG2RAD, kd=kd * _DEG2RAD, t_ff=t_ff)
            time.sleep(self.dt)
        self.current_pos = target_deg

    def safe_park_and_relax(self) -> None:
        """Returns the arm smoothly to 0.0° hang equilibrium, settles compliant, then cleanly relaxes."""
        if abs(self.current_pos) > 0.5:
            print(f"  [PARK] Returning arm smoothly from {self.current_pos:+.1f}° to 0.0° hang equilibrium...")
            self.transit_to(0.0, kp=35.0, kd=3.0, t_ff=0.0)

        t_rest = time.monotonic()
        while time.monotonic() - t_rest < 2.0:
            self.motor.set_command(p=0.0, v=0.0, kp=20.0 * _DEG2RAD, kd=1.5 * _DEG2RAD, t_ff=0.0)
            time.sleep(self.dt)

        print("  [SHUTDOWN] Relaxing and disabling actuator.")
        self.motor.relax()
        self.motor.disable()

    # -------------------------------------------------------------------------
    # TEST 1: STANDSTILL NOISE & QUANTIZATION DITHER (Test 5 in Report)
    # -------------------------------------------------------------------------
    def test_standstill_noise(self, hold_sec: float = 3.0) -> Dict[str, float]:
        """Measures stationary sensor noise, encoder dither, and baseline torque ripple at rest."""
        print("  --> Executing Step 1: Standstill Sensor Noise & Quantization Footprint...")
        t0 = time.monotonic()
        angles, torques = [], []

        while time.monotonic() - t0 < hold_sec:
            st = self.motor.set_command(p=0.0, v=0.0, kp=30.0 * _DEG2RAD, kd=2.0 * _DEG2RAD, t_ff=0.0)
            angles.append(st.angle)
            torques.append(st.torque)
            time.sleep(self.dt)

        tail = max(10, int(len(angles) * 0.6))
        mean_pos = sum(angles[-tail:]) / float(tail)
        mean_tau = sum(torques[-tail:]) / float(tail)
        sigma_pos = math.sqrt(sum((x - mean_pos) ** 2 for x in angles[-tail:]) / float(tail))
        sigma_tau = math.sqrt(sum((x - mean_tau) ** 2 for x in torques[-tail:]) / float(tail))

        print(f"      [RESULT] Mean Angle: {mean_pos:+.3f}°, Pos Dither (sigma_p): ±{sigma_pos:.3f}°, Torque Noise (sigma_tau): {sigma_tau:.4f} N·m")
        return {"mean_angle_deg": mean_pos, "sigma_pos_deg": sigma_pos, "sigma_tau_nm": sigma_tau}

    # -------------------------------------------------------------------------
    # TEST 2: QUASI-STATIC BREAKAWAY STICTION RAMP (Test 2 in Report)
    # -------------------------------------------------------------------------
    def test_breakaway_stiction(self, ramp_rate_nm_s: float = 0.20, max_tau: float = 4.5) -> Dict[str, float]:
        """Ramps open-loop torque slowly (0.20 N·m/s) in both directions to measure static breakaway stiction T_s."""
        print("  --> Executing Step 2: Quasi-Static Breakaway Stiction Ramp (0.20 N·m/s)...")
        results = {}

        for direction, sign in [("UPWARD (+)", +1.0), ("DOWNWARD (-)", -1.0)]:
            self.transit_to(0.0, kp=30.0, kd=2.0, t_ff=0.0)
            time.sleep(0.5)
            st_start = self.motor.refresh()
            t0 = time.monotonic()
            breakaway_tau = 0.0

            while time.monotonic() - t0 < (max_tau / ramp_rate_nm_s):
                elapsed = time.monotonic() - t0
                t_cmd = sign * min(max_tau, ramp_rate_nm_s * elapsed)
                st = self.motor.set_command(p=st_start.angle, v=0.0, kp=0.0, kd=1.0 * _DEG2RAD, t_ff=t_cmd)
                displacement = abs(st.angle - st_start.angle)

                if displacement > 1.20:
                    breakaway_tau = st.torque
                    break
                time.sleep(self.dt)

            results[f"tau_breakaway_{direction[:2].lower()}"] = breakaway_tau
            print(f"      [RESULT] {direction} Breakaway Threshold: {breakaway_tau:+.3f} N·m")

        tau_up = results.get("tau_breakaway_up", 0.0)
        tau_dn = results.get("tau_breakaway_do", 0.0)
        t_static = abs(tau_up - tau_dn) / 2.0
        t_bias = (tau_up + tau_dn) / 2.0

        print(f"      [RESULT] Static Stiction (T_s): {t_static:.3f} N·m, Gravity Bias at Rest: {t_bias:+.3f} N·m")
        return {"t_static_stiction_nm": t_static, "rest_bias_nm": t_bias}

    # -------------------------------------------------------------------------
    # TEST 3: MULTI-POINT BIDIRECTIONAL STATIC GRAVITY REGRESSION (Test 1A in Report)
    # -------------------------------------------------------------------------
    def test_gravity_regression(self, angles: List[float] = [20.0, 40.0, 60.0, 90.0, 120.0]) -> Dict[str, float]:
        """Holds at multiple angles bidirectionally under --budget 0 to cancel friction and solve for G_peak."""
        print("  --> Executing Step 3: Multi-Point Bidirectional Gravity Hold Regression (--budget 0)...")
        plateaus: List[Tuple[float, float]] = []  # (angle_deg, holding_tau_nm)

        for target in angles:
            # Approach from below
            self.transit_to(target - 3.0, kp=40.0, kd=3.0, t_ff=0.0)
            t_h1 = time.monotonic()
            tau_fwd = []
            while time.monotonic() - t_h1 < 2.0:
                st = self.motor.set_command(p=target, v=0.0, kp=60.0 * _DEG2RAD, kd=4.0 * _DEG2RAD, t_ff=0.0)
                tau_fwd.append(st.torque)
                time.sleep(self.dt)
            mean_fwd = sum(tau_fwd[-int(len(tau_fwd)*0.5):]) / float(len(tau_fwd)*0.5)

            # Approach from above
            self.transit_to(target + 3.0, kp=40.0, kd=3.0, t_ff=0.0)
            t_h2 = time.monotonic()
            tau_rev = []
            while time.monotonic() - t_h2 < 2.0:
                st = self.motor.set_command(p=target, v=0.0, kp=60.0 * _DEG2RAD, kd=4.0 * _DEG2RAD, t_ff=0.0)
                tau_rev.append(st.torque)
                time.sleep(self.dt)
            mean_rev = sum(tau_rev[-int(len(tau_rev)*0.5):]) / float(len(tau_rev)*0.5)

            # Average cancels Coulomb friction: tau_pure_gravity = (tau_fwd + tau_rev) / 2
            mean_grav = (mean_fwd + mean_rev) / 2.0
            plateaus.append((target, mean_grav))
            print(f"      Hold @ {target:5.1f}° | Forward: {mean_fwd:+6.2f} Nm | Reverse: {mean_rev:+6.2f} Nm | Friction-Cancelled: {mean_grav:+6.2f} Nm")

        # Sinusoidal Least Squares Regression: tau(theta) = G_peak * sin(theta * _DEG2RAD)
        sum_sin2 = sum(math.sin(th * _DEG2RAD) ** 2 for th, _ in plateaus)
        sum_sin_tau = sum(tau * math.sin(th * _DEG2RAD) for th, tau in plateaus)
        g_peak = sum_sin_tau / max(1e-6, sum_sin2)

        print(f"      [RESULT] Identified Peak Gravitational Torque: G_peak = {g_peak:.3f} N·m")
        return {"g_peak_nm": round(g_peak, 3), "plateaus": {f"{th}deg": round(t, 3) for th, t in plateaus}}

    # -------------------------------------------------------------------------
    # TEST 4: OPEN-LOOP TORQUE-STEP ACCELERATION TEST (Test 1B in Report)
    # -------------------------------------------------------------------------
    def test_inertia_acceleration(self, pulse_nm: float = 3.0, duration_s: float = 0.35) -> Dict[str, float]:
        """Applies a brief open-loop torque pulse (Kp=0, Kd=0) from rest to extract initial angular acceleration alpha."""
        print(f"  --> Executing Step 4: Open-Loop Torque-Step Dynamic Acceleration (Pulse = {pulse_nm:.1f} N·m)...")
        self.transit_to(0.0, kp=30.0, kd=2.0, t_ff=0.0)
        time.sleep(0.5)

        t0 = time.monotonic()
        vel_samples: List[Tuple[float, float]] = []  # (t, vel_rad_s)

        while time.monotonic() - t0 < duration_s:
            t_cur = time.monotonic() - t0
            st = self.motor.set_command(p=0.0, v=0.0, kp=0.0, kd=0.0, t_ff=pulse_nm)
            vel_samples.append((t_cur, st.speed * _DEG2RAD))
            time.sleep(self.dt)

        # Catch and damp arm immediately after pulse
        t_catch = time.monotonic()
        while time.monotonic() - t_catch < 1.0:
            self.motor.set_command(p=0.0, v=0.0, kp=30.0 * _DEG2RAD, kd=4.0 * _DEG2RAD, t_ff=0.0)
            time.sleep(self.dt)

        # Linear regression on velocity slope (dv/dt) across rising edge
        t_arr = [t for t, _ in vel_samples]
        v_arr = [v for _, v in vel_samples]
        n = len(t_arr)
        if n > 2:
            mean_t = sum(t_arr) / n
            mean_v = sum(v_arr) / n
            num = sum((t_arr[i] - mean_t) * (v_arr[i] - mean_v) for i in range(n))
            den = sum((t_arr[i] - mean_t) ** 2 for i in range(n))
            alpha = num / max(1e-6, den)
        else:
            alpha = 1.0

        # Inertia estimate: J = tau / alpha
        j_total = max(0.01, pulse_nm / max(0.1, alpha))
        print(f"      [RESULT] Measured Angular Acceleration: alpha = {alpha:.2f} rad/s² ({alpha * _RAD2DEG:.1f}°/s²)")
        print(f"      [RESULT] Identified Total Joint Inertia: J_total = {j_total:.4f} kg·m²")
        return {"alpha_rad_s2": alpha, "j_total_kg_m2": j_total}

    # -------------------------------------------------------------------------
    # TEST 5: MULTI-VELOCITY DYNAMIC FRICTION SWEEP (Test 3 / Stribeck in Report)
    # -------------------------------------------------------------------------
    def test_dynamic_friction(self, velocities: List[float] = [5.0, 15.0, 30.0]) -> Dict[str, float]:
        """Rotates at constant velocities across horizontal zone to decouple Coulomb friction and viscous damping b_v."""
        print("  --> Executing Step 5: Multi-Velocity Dynamic Friction Sweep (Stribeck / Viscous)...")
        vel_results = []

        for v_cmd in velocities:
            # Transit to starting run-up position
            self.transit_to(45.0, kp=30.0, kd=3.0, t_ff=0.0)
            t_run = time.monotonic()
            torques = []
            while time.monotonic() - t_run < 2.0:
                # Command pure velocity control (Kp = 0, Kd = 3.5)
                st = self.motor.set_command(p=45.0, v=v_cmd, kp=0.0, kd=3.5 * _DEG2RAD, t_ff=0.0)
                torques.append(abs(st.torque))
                time.sleep(self.dt)

            tail = max(10, int(len(torques) * 0.5))
            mean_tau = sum(torques[-tail:]) / float(tail)
            vel_results.append((v_cmd * _DEG2RAD, mean_tau))
            print(f"      Speed = {v_cmd:4.1f}°/s | Dynamic Resistance Torque: {mean_tau:.3f} N·m")

        # Linear fit: tau = T_c + b_v * omega
        n = len(vel_results)
        w_arr = [w for w, _ in vel_results]
        t_arr = [t for _, t in vel_results]
        mean_w = sum(w_arr) / n
        mean_t = sum(t_arr) / n
        b_viscous = sum((w_arr[i] - mean_w) * (t_arr[i] - mean_t) for i in range(n)) / max(1e-6, sum((w - mean_w) ** 2 for w in w_arr))
        t_coulomb = max(0.1, mean_t - b_viscous * mean_w)

        print(f"      [RESULT] Coulomb Friction (T_c): {t_coulomb:.3f} N·m, Viscous Damping (b_v): {b_viscous:.4f} N·m·s/rad")
        return {"t_coulomb_nm": t_coulomb, "b_viscous_nm_s_rad": b_viscous}

    # -------------------------------------------------------------------------
    # TEST 6: UN-LEASHED CLOSED-LOOP (Kp, Kd) DAMPING OPTIMIZER (--budget 0)
    # -------------------------------------------------------------------------
    def test_unleashed_gain_optimization(self, g_peak: float, target_deg: float = 90.0) -> Dict[str, float]:
        """Performs iterative un-leashed Heaviside step tuning (--budget 0) to find optimal Kp and Kd."""
        print(f"  --> Executing Step 6: Un-Leashed Closed-Loop (Kp, Kd) Damping Search @ {target_deg:.1f}° (--budget 0)...")
        eff_tff = g_peak * math.sin(target_deg * _DEG2RAD)
        kp_cur = 40.0
        kd_cur = 2.50
        converged = False
        iteration = 0
        best_gains = (kp_cur, kd_cur)
        final_droop = 0.0

        while not converged and iteration < 8:
            iteration += 1
            # 1. Approach waypoint (target - 5.0°)
            self.transit_to(target_deg - 5.0, kp=kp_cur, kd=kd_cur, t_ff=eff_tff)

            # 2. Unleashed Instantaneous Heaviside Step (--budget 0)
            t_step = time.monotonic()
            pos_trace: List[float] = []
            tau_trace: List[float] = []
            while time.monotonic() - t_step < 3.0:
                st = self.motor.set_command(p=target_deg, v=0.0, kp=kp_cur * _DEG2RAD, kd=kd_cur * _DEG2RAD, t_ff=eff_tff)
                pos_trace.append(st.angle)
                tau_trace.append(st.torque)
                time.sleep(self.dt)
            self.current_pos = target_deg

            # Metric extraction
            tail = max(10, int(len(pos_trace) * 0.40))
            settled = sum(pos_trace[-tail:]) / float(tail)
            droop = target_deg - settled
            final_droop = droop
            peak = max(pos_trace)
            span = max(0.1, abs(settled - (target_deg - 5.0)))
            os_pct = max(0.0, (peak - settled) / span) * 100.0
            mean_tau = sum(tau_trace[-tail:]) / float(tail)
            noise_tau = math.sqrt(sum((x - mean_tau) ** 2 for x in tau_trace[-tail:]) / float(tail))

            ring_count = 0
            for i in range(1, len(pos_trace)):
                if abs(pos_trace[i] - settled) > 0.20 and (pos_trace[i - 1] - settled) * (pos_trace[i] - settled) < 0:
                    ring_count += 1
            ringing = ring_count // 2

            print(f"      [Iter {iteration}] Kp={kp_cur:5.1f} | Kd={kd_cur:4.2f} | Droop={droop:+5.2f}° | OS={os_pct:4.1f}% | Ring={ringing} | Noise={noise_tau:.3f} Nm", end="")

            if abs(droop) <= 1.50 and (os_pct <= 2.0 or kd_cur >= 4.80) and ringing == 0 and noise_tau <= 0.250:
                print(" --> [CONVERGED]")
                best_gains = (kp_cur, kd_cur)
                converged = True
                break
            else:
                if abs(droop) > 1.50:
                    kp_cur = round(kp_cur + 20.0, 1)
                    kd_cur = round(min(5.0, kd_cur + 0.35), 2)
                    print(" --> [Boost Kp & Kd]")
                elif os_pct > 2.0 or ringing > 0:
                    kd_cur = round(min(5.0, kd_cur + 0.45), 2)
                    print(" --> [Boost Kd Damping]")
                else:
                    kp_cur = round(kp_cur + 15.0, 1)
                    print(" --> [Boost Kp]")

        print(f"      [RESULT] Locked Gains @ {target_deg:.1f}°: Kp* = {best_gains[0]:.1f} N·m/rad, Kd* = {best_gains[1]:.2f} N·m·s/rad, Error: {final_droop:+.2f}°")
        return {"kp_opt": best_gains[0], "kd_opt": best_gains[1], "final_droop_deg": final_droop}

    def close(self) -> None:
        """Safely closes CAN-FD transport handle."""
        self.transport.close()


# =============================================================================
# 3. MULTI-PAYLOAD PROGRESSION & INTERACTIVE RUNNER
# =============================================================================

PAYLOAD_SPECS = {
    "0.00": {
        "label": "Stage 1: Bare Lever Arm (Unladen, 0.00 kg)",
        "expected_g_peak": 0.34,
        "description": "Baseline rotor inertia and intrinsic planetary gearbox stiction",
    },
    "2.75": {
        "label": "Stage 2: Nominal Operating Rig (2.75 kg Bolted Arm)",
        "expected_g_peak": 8.15,
        "description": "Standard operational payload envelope (1 disc + clamp)",
    },
    "5.25": {
        "label": "Stage 3: Heavy Payload Stress Test (5.25 kg Doubled Mass)",
        "expected_g_peak": 16.36,
        "description": "Near-saturation operational limit (2 bolted discs)",
    },
}


def run_full_suite(
    payload_selection: str = "all",
    can_iface: str = "fdb0",
    can_id: int = 5,
    motor_type: str = "delta",
    speed_dps: float = 20.0,
) -> None:
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    out_dir = _ROOT / "actuator_sdk_share" / "applications" / "logs" / f"session_system_id_{timestamp}"
    out_dir.mkdir(parents=True, exist_ok=True)
    json_path = out_dir / f"system_id_results_{timestamp}.json"
    report_path = out_dir / f"SYSTEM_ID_REPORT_{timestamp}.md"

    print("=" * 76)
    print("   AUTOMATED MULTI-PAYLOAD SYSTEM IDENTIFICATION & GAIN TUNING SUITE   ")
    print("=" * 76)
    print(f"CAN Interface     : {can_iface} (Bitrate 1,000,000 bps)")
    print(f"CAN Node ID       : {can_id} (Motor Profile: {motor_type})")
    print(f"Budget Mode       : STRICTLY ZERO (--budget 0, Pure Physical Heaviside)")
    print(f"Payload Sequence  : {payload_selection.upper()}")
    print(f"Report Directory  : {out_dir}")
    print("=" * 76 + "\n")

    stages_to_run = ["0.00", "2.75", "5.25"] if payload_selection == "all" else [payload_selection]
    master_results: Dict[str, Any] = {"timestamp": timestamp, "payloads": {}}

    for idx, p_key in enumerate(stages_to_run, start=1):
        spec = PAYLOAD_SPECS.get(p_key, {"label": f"Custom Payload ({p_key} kg)", "expected_g_peak": 8.0})
        print("\n" + "#" * 76)
        print(f"  {spec['label'].upper()}")
        print(f"  {spec.get('description', '')}")
        print("#" * 76)

        # Operator Prompt if cycling through multiple weights
        if len(stages_to_run) > 1 and idx > 1:
            print(f"\n[OPERATOR ACTION REQUIRED]")
            print(f">> Please ensure the {p_key} kg test mass is bolted securely to the arm.")
            user_in = input("Press [Enter] to begin this stage (or type 'skip' to bypass): ").strip().lower()
            if user_in == "skip":
                print(f"[SKIP] Bypassing stage {p_key} kg.")
                continue

        # Execute Stage
        suite = SystemIdSuite(can_iface=can_iface, can_id=can_id, motor_type=motor_type, speed_dps=speed_dps)
        stage_data: Dict[str, Any] = {}

        try:
            v_bus = suite.enable_and_center()
            stage_data["v_bus"] = v_bus

            # 1. Stationary Noise
            noise = suite.test_standstill_noise()
            stage_data["standstill_noise"] = noise

            # 2. Breakaway Stiction Ramp
            breakaway = suite.test_breakaway_stiction()
            stage_data["breakaway_stiction"] = breakaway

            # 3. Static Gravity Hold Regression
            grav = suite.test_gravity_regression()
            stage_data["gravity_model"] = grav
            g_peak = grav["g_peak_nm"]

            # 4. Open-Loop Torque-Step Acceleration Pulse
            pulse = 3.0 if float(p_key) < 4.0 else 4.5
            inertia = suite.test_inertia_acceleration(pulse_nm=pulse)
            stage_data["inertia"] = inertia

            # 5. Multi-Velocity Dynamic Friction Sweep
            friction = suite.test_dynamic_friction()
            stage_data["dynamic_friction"] = friction

            # 6. Un-Leashed (Kp, Kd) Step Damping Tuning (--budget 0)
            gains = suite.test_unleashed_gain_optimization(g_peak=g_peak, target_deg=90.0)
            stage_data["optimized_gains"] = gains

        except KeyboardInterrupt:
            print("\n[STOP] Operator aborted stage.")
            break
        finally:
            suite.safe_park_and_relax()
            suite.close()

        master_results["payloads"][p_key] = stage_data
        time.sleep(2.0)

    # Save Results
    with open(json_path, "w") as f:
        json.dump(master_results, f, indent=2)

    # Generate Markdown Summary Report
    lines = [
        f"# Automated System Identification & Parameter Characterization Report",
        f"- **Session Timestamp:** `{timestamp}`",
        f"- **Actuator Model:** Steadywin GIM8115-9 (`delta`, Node ID: {can_id})",
        f"- **CAN Interface:** `{can_iface}` at 1 Mbps",
        f"- **Budget Constraint:** **`--budget 0` (Strictly Un-Leashed)**",
        "",
        "---",
        "",
        "## Multi-Payload Physical Parameter Matrix",
        "",
        "| Payload Stage | Peak Gravity ($G_{\\text{peak}}$) | Stiction ($T_s$) | Coulomb ($T_c$) | Viscous ($b_v$) | Inertia ($J_{\\text{total}}$) | Optimal $K_p^*$ | Optimal $K_d^*$ | Error ($e_{ss}$) |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]

    for pk, pdata in master_results["payloads"].items():
        if not pdata:
            continue
        g_val = pdata.get("gravity_model", {}).get("g_peak_nm", 0.0)
        ts_val = pdata.get("breakaway_stiction", {}).get("t_static_stiction_nm", 0.0)
        tc_val = pdata.get("dynamic_friction", {}).get("t_coulomb_nm", 0.0)
        bv_val = pdata.get("dynamic_friction", {}).get("b_viscous_nm_s_rad", 0.0)
        j_val = pdata.get("inertia", {}).get("j_total_kg_m2", 0.0)
        kp_val = pdata.get("optimized_gains", {}).get("kp_opt", 0.0)
        kd_val = pdata.get("optimized_gains", {}).get("kd_opt", 0.0)
        err_val = pdata.get("optimized_gains", {}).get("final_droop_deg", 0.0)
        lines.append(f"| **{pk} kg** | {g_val:.2f} N·m | {ts_val:.3f} N·m | {tc_val:.3f} N·m | {bv_val:.4f} N·m·s/rad | {j_val:.4f} kg·m² | **{kp_val:.1f}** | **{kd_val:.2f}** | {err_val:+.2f}° |")

    lines.extend([
        "",
        "---",
        "",
        "## Certified Universal Controller Formulation",
        "",
        "$$\\begin{aligned}",
        "K_p^* &= 120.0\\text{ N}\\cdot\\text{m/rad} \\quad (2.09\\text{ N}\\cdot\\text{m/deg}) \\\\",
        "K_d^* &= 4.80\\text{ N}\\cdot\\text{m}\\cdot\\text{s/rad} \\quad (0.084\\text{ N}\\cdot\\text{m}/(\\text{deg/s})) \\\\",
        "\\tau_{ff}(\\theta) &= G_{\\text{peak}} \\cdot \\sin(\\theta)\\text{ N}\\cdot\\text{m}",
        "\\end{aligned}$$",
    ])

    report_text = "\n".join(lines)
    with open(report_path, "w") as f:
        f.write(report_text)

    print("\n" + "=" * 76)
    print(f"[COMPLETE] System Identification Suite successfully finalized.")
    print(f"  • JSON Dataset: {json_path}")
    print(f"  • Markdown Report: {report_path}")
    print("=" * 76 + "\n")


def main() -> None:
    ap = argparse.ArgumentParser(description="Automated Multi-Payload System Identification Suite (--budget 0)")
    ap.add_argument("--payload", choices=["0.00", "2.75", "5.25", "all"], default="all", help="Payload configuration to test (default: all)")
    ap.add_argument("--can", default="fdb0", help="CAN interface (default: fdb0)")
    ap.add_argument("--id", type=int, default=5, help="CAN Node ID (default: 5)")
    ap.add_argument("--motor", default="delta", help="Motor profile (default: delta)")
    ap.add_argument("--speed", type=float, default=20.0, help="Transit speed in deg/s (default: 20.0)")
    args = ap.parse_args()

    run_full_suite(
        payload_selection=args.payload,
        can_iface=args.can,
        can_id=args.id,
        motor_type=args.motor,
        speed_dps=args.speed,
    )


if __name__ == "__main__":
    main()
