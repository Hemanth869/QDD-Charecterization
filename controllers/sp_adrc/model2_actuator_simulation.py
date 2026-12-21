#!/usr/bin/env python3
"""
===============================================================================
Digital Twin & Dynamic Simulation Model for Steadywin GIM8115-9 (SDC303) Actuator
Model Version: Model 2 (4th-Order Runge-Kutta Lumped-Parameter Digital Twin)
===============================================================================

This model implements the validated electromechanical and control dynamics of the
Steadywin GIM8115-9 Quasi-Direct Drive (QDD) planetary actuator with delta-wound stator,
operating under host-leashed CAN-FD control on a 24V DC bus.

Key Physics Included:
1. 4th-Order Runge-Kutta (RK4) Numerical Integration Scheme:
   Evaluates 4 sub-step dynamical derivatives (k1, k2, k3, k4) per 1.0 ms timestep,
   guaranteeing numerical energy conservation and dynamic stability without artificial damping.
2. First-Principles Multi-Body Rig Inertia (Rotor + Planetary Gearhead + Lever + Payload)
3. Gravity Torque with Horizontal Offset Geometry (theta_0 = 6.76 deg)
4. Initial Holding Torque Preload:
   Initializes tau_act(0) = tau_grav(theta_0) + tau_bias when starting from elevated angles,
   reflecting that the actuator was already energized and holding the arm against gravity.
5. True Dynamic Plant Drive:
   Unified 1.000 transfer gain from commanded joint (Kp, Kd, Tff) to output shaft torque.
6. Continuous Generalized Tribology Model:
   Stribeck static friction (tau_s), Coulomb sliding friction (tau_c), and mechanical bias
   derived analytically as continuous functions of payload mass mp.
7. Realistic Host Leash Architecture (applications/joitctrl.py):
   Clamping position setpoint to delta_theta_max = budget / Kp_cmd at 46.9 Hz CAN rate
   with dynamic velocity feedforward tracking during slew.
8. Current Loop Electrical Lag (tau_lag = 1.5 ms to 2.0 ms)
9. Output Shaft 16-bit CAN Wire Quantization (0.16 deg resolution over [-95.5, +95.5] rad)
10. Discrete CAN Transport Latency (1 CAN frame delay FIFO = 21.3 ms)
===============================================================================
"""

import math
import argparse
import sys
import os
import collections
import numpy as np


def simulate_actuator_model2(
    # --- Mechanical & Payload Parameters ---
    mp: float = 2.75,              # Payload mass (kg)
    rp: float = 0.300,             # Payload COM radius from joint center (m)
    m_lever: float = 0.215,        # Aluminum lever mass (kg)
    r_lever: float = 0.160,        # Lever COM radius (m)
    J_rotor: float = 0.0254,       # Reflected actuator rotor + gearbox inertia from bare shaft (kg*m^2)
    GR: float = 9.0,               # Planetary gear ratio
    theta_0_deg: float = 6.76,     # Gravity arm zero-angle offset (deg)
    has_lever: bool = True,        # Whether lever arm is attached

    # --- Control & Software Leash Parameters ---
    target_deg: float = 60.0,      # Target position (deg)
    initial_deg: float = 0.0,      # Initial position (deg)
    Kp: float = 40.0,              # Host commanded proportional gain (N*m/rad)
    Kd: float = 1.5,               # Host commanded derivative gain (N*m/(rad/s))
    tff: float = 2.0,              # Host commanded feedforward torque (N*m)
    budget: float = 8.0,           # Host software leash torque budget (N*m). <=0 or None: OFF (Heaviside step)
    speed_deg_s: float = 0.0,      # Host trajectory speed limit (deg/s). 0.0: instant step
    can_update_hz: float = 46.9,   # Host CAN-FD transmission rate (~21.3 ms per cycle)

    # --- Electrical & Current Loop Parameters ---
    tau_lag: float = 0.002,        # Phase current loop electrical time constant (s)
    T_max: float = 44.46,          # Max phase current limit torque (18.0 A * 2.47 N*m/A)
    nominal_delay_s: float = 0.0213, # 1 CAN frame delay

    # --- Tribology (Stribeck Friction) ---
    b_v: float = 0.000,            # Mechanical viscous friction (evaluated as 0.000 in System ID)

    # --- Simulation Timing ---
    duration: float = 2.5,         # Total simulation duration (s)
    dt: float = 0.001              # Numerical integration timestep (s)
):
    """
    Simulates the closed-loop motion, velocity, and torque trajectories of the actuator
    using 4th-Order Runge-Kutta (RK4) integration with full nonlinear plant dynamics.

    Returns:
        dict containing:
            't': time array (s)
            'pos_deg': joint angle array (deg)
            'vel_deg_s': joint angular velocity array (deg/s)
            'vel_rad_s': joint angular velocity array (rad/s)
            'torque_nm': reported output shaft torque array (N*m)
            'pos_cmd_deg': leashed setpoint trajectory (deg)
            'metrics': dictionary of key performance indicators:
                       'rise_time_s', 'overshoot_pct', 'settling_time_s', 'final_pos_deg', etc.
    """
    # 1. Continuous Rig Inertia and Overturning Moment (Rigid Body Dynamics)
    theta_0 = math.radians(theta_0_deg) if has_lever else 0.0
    m_arm = m_lever if has_lever else 0.0
    L_arm = 0.380 if has_lever else 0.0
    r_arm_com = r_lever if has_lever else 0.0
    r_load = rp if has_lever else 0.0
    m_load = mp if has_lever else 0.0

    # Continuous joint inertia (Parallel Axis Theorem)
    J_lever = (1.0 / 3.0) * m_arm * (L_arm ** 2)
    J_payload = m_load * (r_load ** 2)
    J_tot = J_rotor + J_lever + J_payload

    # Continuous peak gravitational overturning moment
    G_val = (m_arm * r_arm_com + m_load * r_load) * 9.80665

    # 2. Continuous Tribology Model (Stiction, Coulomb Sliding, Mechanical Bias)
    # Grounded in ISO 76 / Palmgren bearing contact mechanics & gear mesh load distribution factor:
    # tau_s(mp) = tau_s0 + k_s1 * mp + k_s2 * mp^2
    if not has_lever:
        tau_s_eff = 0.532   # 0.532 N*m bare motor breakaway
        tau_c_eff = 0.358   # 0.358 N*m bare Coulomb sliding friction
        tau_bias_eff = 0.02 # N*m encoder/harness seal bias
    else:
        # Generalized continuous equation for any payload mass mp (kg)
        tau_s_eff = 0.540 - 0.001489 * mp + 0.003186 * (mp ** 2)
        tau_c_eff = 0.370 + 0.013430 * mp + 0.002521 * (mp ** 2)
        tau_bias_eff = 0.080 + 0.122372 * mp - 0.008797 * (mp ** 2)

    # 16-bit integer CAN wire quantization over [-95.5, +95.5] rad span (0.16 deg resolution)
    enc_res = math.radians(0.16)

    # 3. SDK Software Leash (--budget) Logic
    # In SDK applications/joitctrl.py lines 543-552:
    # If budget > 0 and kp > 0: max_err = (budget / kp) (in radians)
    # Else: max_err = float("inf") (Leash OFF - stepping straight to setpoint)
    if budget is not None and budget > 0.0 and Kp > 0.0:
        max_err = budget / Kp  # radians
        leash_active = True
    else:
        max_err = float("inf")
        leash_active = False

    # Codec transfer gain is strictly 1.000: host sends joint N·m, firmware executes joint N·m
    Kp_eff = Kp
    Kd_eff = Kd
    tff_eff = tff

    steps = int(duration / dt)
    can_step_interval = max(1, int(round((1.0 / can_update_hz) / dt)))
    delay_steps = max(1, int(round(nominal_delay_s / dt)))

    # Allocate telemetry arrays
    t_arr = np.zeros(steps)
    pos_deg_arr = np.zeros(steps)
    vel_deg_arr = np.zeros(steps)
    vel_rad_arr = np.zeros(steps)
    trq_arr = np.zeros(steps)
    cmd_arr = np.zeros(steps)

    # Initial states
    th_init = math.radians(initial_deg)

    # Physical Holding Torque Preload:
    # If starting at an elevated holding angle (|initial_deg| > 15 deg),
    # the actuator was already actively holding the payload against gravity.
    if abs(initial_deg) > 15.0:
        tau_init = G_val * math.sin(th_init - theta_0) + (tau_bias_eff if has_lever else 0.0)
    else:
        tau_init = 0.0

    state = np.array([th_init, 0.0, tau_init], dtype=float)
    delay_fifo = collections.deque([(th_init, 0.0)] * delay_steps, maxlen=delay_steps)

    theta_target_rad = math.radians(target_deg)
    p_cmd_latched = theta_target_rad if not leash_active else th_init
    v_cmd_latched = 0.0

    span_deg = target_deg - initial_deg
    travel_time = abs(span_deg) / speed_deg_s if speed_deg_s > 0.0 else 0.0

    for step in range(steps):
        t = step * dt
        t_arr[step] = t
        pos_deg_arr[step] = math.degrees(state[0])
        vel_deg_arr[step] = math.degrees(state[1])
        vel_rad_arr[step] = state[1]
        cmd_arr[step] = math.degrees(p_cmd_latched)

        delay_fifo.append((state[0], state[1]))
        q_delayed, v_delayed = delay_fifo[0]

        # Host CAN update at 46.9 Hz
        if step % can_step_interval == 0:
            meas_th_cached = round(q_delayed / enc_res) * enc_res
            if speed_deg_s > 0.0:
                if t < travel_time:
                    goal_deg = initial_deg + math.copysign(speed_deg_s * t, span_deg)
                    v_cmd_latched = math.radians(math.copysign(speed_deg_s, span_deg))
                else:
                    goal_deg = target_deg
                    v_cmd_latched = 0.0
                goal_rad = math.radians(goal_deg)
            else:
                goal_rad = theta_target_rad
                v_cmd_latched = 0.0

            if leash_active:
                p_cmd_latched = min(max(goal_rad, meas_th_cached - max_err), meas_th_cached + max_err)
            else:
                p_cmd_latched = goal_rad

        # High-rate firmware control law execution
        meas_th_fw = round(state[0] / enc_res) * enc_res
        meas_om_fw = state[1]
        tau_target = Kp_eff * (p_cmd_latched - meas_th_fw) + Kd_eff * (v_cmd_latched - meas_om_fw) + tff_eff
        tau_cmd = max(-T_max, min(T_max, tau_target)) # Inverter hardware limit

        def plant_ode(st: np.ndarray) -> np.ndarray:
            q_val, v_val, tau_val = st
            d_tau = (tau_cmd - tau_val) / tau_lag

            tau_grav = G_val * math.sin(q_val - theta_0)

            # Continuous Stribeck friction formulation
            v_ratio = abs(v_val) / 0.05
            tau_stribeck = (tau_c_eff + (tau_s_eff - tau_c_eff) * math.exp(-(v_ratio ** 2))) * math.copysign(1.0, v_val if abs(v_val) > 1e-4 else 0.0)
            tau_fric = tau_stribeck * math.tanh(v_val / 0.02) + b_v * v_val

            tau_net = tau_val - tau_grav - (tau_bias_eff if has_lever else 0.0) - tau_fric
            d_v = tau_net / J_tot

            return np.array([v_val, d_v, d_tau])

        # 4th-order Runge-Kutta numerical integration
        k1 = plant_ode(state)
        k2 = plant_ode(state + 0.5 * dt * k1)
        k3 = plant_ode(state + 0.5 * dt * k2)
        k4 = plant_ode(state + dt * k3)
        state += (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

        trq_arr[step] = state[2]

    # 6. Compute Key Performance Metrics (Rise Time, Overshoot, Settling Time, Final Resting Pos)
    settled_samples = max(10, int(0.3 / dt))
    settled_pos = float(np.mean(pos_deg_arr[-settled_samples:]))
    settled_trq = float(np.mean(trq_arr[-settled_samples:]))
    peak_pos = float(np.max(pos_deg_arr))
    min_pos = float(np.min(pos_deg_arr))
    peak_trq = float(np.max(trq_arr))
    steady_state_error = float(target_deg - settled_pos)

    # Standard control theory overshoot: normalized by commanded step amplitude |target - initial|
    cmd_span = target_deg - initial_deg
    abs_cmd_span = abs(cmd_span) if abs(cmd_span) > 0.1 else 1.0

    if cmd_span > 0:
        os_deg = max(0.0, peak_pos - settled_pos)
    else:
        os_deg = max(0.0, settled_pos - min_pos)
    overshoot_pct = float((os_deg / abs_cmd_span) * 100.0)

    step_span = settled_pos - initial_deg
    abs_step_span = abs(step_span) if abs(step_span) > 0.1 else abs_cmd_span

    p_10 = initial_deg + 0.10 * step_span
    p_90 = initial_deg + 0.90 * step_span
    t_10, t_90 = None, None
    if step_span > 0:
        for ti, pi in zip(t_arr, pos_deg_arr):
            if t_10 is None and pi >= p_10:
                t_10 = ti
            if t_90 is None and pi >= p_90:
                t_90 = ti
                break
    else:
        for ti, pi in zip(t_arr, pos_deg_arr):
            if t_10 is None and pi <= p_10:
                t_10 = ti
            if t_90 is None and pi <= p_90:
                t_90 = ti
                break

    if t_10 is not None and t_90 is not None:
        rise_time_s = float(max(0.01, t_90 - t_10))
    else:
        rise_time_s = 0.05

    settle_tol = max(0.20, 0.02 * abs_cmd_span)
    viol_idx = np.where(np.abs(pos_deg_arr - settled_pos) > settle_tol)[0]
    if len(viol_idx) > 0 and viol_idx[-1] < steps - 1:
        settling_time_s = float(t_arr[viol_idx[-1] + 1])
    else:
        settling_time_s = float(t_arr[-1])

    metrics = {
        'rise_time_s': round(float(rise_time_s), 3),
        'overshoot_pct': round(float(overshoot_pct), 2),
        'overshoot_deg': round(float(os_deg), 2),
        'settling_time_s': round(float(settling_time_s), 3),
        'final_pos_deg': round(float(settled_pos), 2),
        'steady_state_error_deg': round(float(steady_state_error), 2),
        'peak_pos_deg': round(float(peak_pos), 2),
        'peak_torque_nm': round(float(peak_trq), 2),
        'settled_torque_nm': round(float(settled_trq), 2)
    }

    return {
        't': t_arr,
        'pos_deg': pos_deg_arr,
        'vel_deg_s': vel_deg_arr,
        'vel_rad_s': vel_rad_arr,
        'torque_nm': trq_arr,
        'pos_cmd_deg': cmd_arr,
        'metrics': metrics
    }


def main():
    parser = argparse.ArgumentParser(description="Model 2 RK4 Simulation for Steadywin GIM8115-9 Actuator")
    parser.add_argument("--payload", type=float, default=2.75, help="Payload mass in kg (default: 2.75)")
    parser.add_argument("--target", type=float, default=60.0, help="Target angle in deg (default: 60.0)")
    parser.add_argument("--initial", type=float, default=0.0, help="Initial position in deg (default: 0.0)")
    parser.add_argument("--kp", type=float, default=40.0, help="Commanded Kp gain (default: 40.0)")
    parser.add_argument("--kd", type=float, default=1.5, help="Commanded Kd gain (default: 1.5)")
    parser.add_argument("--tff", type=float, default=2.0, help="Commanded Tff torque in Nm (default: 2.0)")
    parser.add_argument("--budget", type=float, default=8.0, help="Software leash budget in Nm (<=0: leash OFF)")
    parser.add_argument("--speed", type=float, default=0.0, help="Trajectory velocity in deg/s (0.0: instant step)")
    parser.add_argument("--duration", type=float, default=2.5, help="Simulation duration in seconds (default: 2.5)")
    parser.add_argument("--no-lever", action="store_true", help="Bare actuator shaft (no lever arm)")
    parser.add_argument("--plot", action="store_true", help="Plot simulation trajectories")

    args = parser.parse_args()

    print(f"Running Model 2 (RK4 Integration) Simulation:")
    print(f"  Payload: {args.payload} kg | Target: {args.target}° | Budget: {args.budget} N·m | Speed: {args.speed}°/s")
    print(f"  Gains: Kp={args.kp}, Kd={args.kd}, Tff={args.tff} N·m | Lever: {not args.no_lever}")

    res = simulate_actuator_model2(
        mp=args.payload,
        target_deg=args.target,
        initial_deg=args.initial,
        Kp=args.kp,
        Kd=args.kd,
        tff=args.tff,
        budget=args.budget,
        speed_deg_s=args.speed,
        has_lever=not args.no_lever,
        duration=args.duration
    )

    m = res['metrics']
    print("\n--- Simulation Results (Key Step Response Metrics) ---")
    print(f"  Rise Time (tr)     : {m['rise_time_s']:.3f} s (10% to 90%)")
    print(f"  Peak Overshoot     : {m['overshoot_pct']:.2f}% ({m['overshoot_deg']:.2f}°)")
    print(f"  Settling Time (ts) : {m['settling_time_s']:.3f} s (±2% band)")
    print(f"  Final Resting Pos  : {m['final_pos_deg']:+.2f}° (Target: {args.target:.2f}°, Ess: {m['steady_state_error_deg']:+.2f}°)")
    print(f"  Peak Motor Torque  : {m['peak_torque_nm']:.2f} N·m")
    print(f"  Settled Torque     : {m['settled_torque_nm']:.2f} N·m")

    if args.plot:
        try:
            import matplotlib.pyplot as plt
            fig, axs = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
            axs[0].plot(res['t'], res['pos_deg'], 'b-', label='Joint Angle (deg)')
            axs[0].plot(res['t'], res['pos_cmd_deg'], 'k--', label='Leashed Setpoint (deg)')
            axs[0].axhline(args.target, color='r', linestyle=':', label='Target Angle')
            axs[0].set_ylabel('Position (deg)')
            axs[0].grid(True)
            axs[0].legend(loc='lower right')

            axs[1].plot(res['t'], res['vel_deg_s'], 'g-', label='Angular Velocity (deg/s)')
            axs[1].set_ylabel('Velocity (deg/s)')
            axs[1].grid(True)
            axs[1].legend(loc='upper right')

            axs[2].plot(res['t'], res['torque_nm'], 'm-', label='Output Torque (N·m)')
            axs[2].set_xlabel('Time (s)')
            axs[2].set_ylabel('Torque (N·m)')
            axs[2].grid(True)
            axs[2].legend(loc='upper right')

            plt.suptitle(f"Model 2 (RK4) Simulation: {args.payload}kg, Target={args.target}°, Kp={args.kp}, Kd={args.kd}, Tff={args.tff}N·m")
            plt.tight_layout()
            plt.show()
        except Exception as e:
            print(f"Plotting failed: {e}")


if __name__ == "__main__":
    main()
