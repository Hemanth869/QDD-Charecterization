# Empirical Characterization, Digital Twin & SPARDC-V3.2 Procedure

This document outlines the end-to-end experimental and modeling procedure for the **Steadywin GIM8115-9** QDD actuator (`CAN ID 5`, `fdb0` at `1 Mbps`, `24 V_DC`, `±15 A`).

---

## 1. Pre-Flight Bus Discovery & Protocol Calibration

1. **Power & Wiring Check:** Connect the 24 V DC bench supply through the dual-pole DC breaker to the GIM8115-9 and attach the Waveshare USB-CAN-FD-B adapter (`fdb0`) with 120 Ω termination.
2. **Bus Enumeration (`can_scan.py`):** Sweep candidate bitrates (`1000`, `500`, `250`, `125 kbps`) across node IDs `1..32` using zero-torque MIT probe frames (`0x7FF...`). Confirm active lock at `1 Mbps`.
3. **Profile Verification:** Ensure the calibrated `delta` motor profile ($K_{T,\text{GR}} = 2.47\text{ N}\cdot\text{m/A}$, full-scale $\pm 44.46\text{ N}\cdot\text{m}$) is active—eliminating the `39.25%` legacy `MIT-Cheetah` ($1.50\text{ N}\cdot\text{m/A}$) torque-scaling error.
4. **Plumb Homing:** Position the pendulum arm vertically downward ($\theta = 0.00^\circ$) and persist the zero offset in `motor_home.json` (avoiding the vendor `0xFA` offset-doubling defect).

---

## 2. Two-Stage Empirical System Identification (V1 & Phase-02 V2)

Execute the structured isolation tests across **Bare Shaft**, **Unladen Lever** ($0.215\text{ kg}$), **Nominal Stance** ($2.75\text{ kg}$), and **Heavy Payload** ($5.25\text{ kg}$ at $r_p = 0.320\text{ m}$):

| Test ID | Protocol | Extracted Parameters |
|---|---|---|
| **Test 0** | Torque-Scale Audit | Verify 12-bit CAN torque packing against $T_{\text{max,hw}} = 44.46\text{ N}\cdot\text{m}$ |
| **Test 1** | Static Gravity Hold | Bidirectional $\pm 4^\circ$ plateau approach $\rightarrow G_{\text{peak}}, \theta_0, k_{\text{scale}}, \tau_{\text{bias}}$ |
| **Test 2** | Slow-Ramp Breakaway | $\pm 0.20\text{ N}\cdot\text{m/s}$ ramp ($K_p=0, K_d=1.0$) $\rightarrow \tau_s, \tau_c$, anisotropy |
| **Test 3** | Pendulum Free Decay | Lift $45^\circ\text{–}60^\circ$, drop to $\tau=0$ $\rightarrow J_{\text{tot}}, \omega_n, \zeta, b_v$ |
| **Test 4** | Open-Loop Torque Step | Step excitation ($K_p=K_d=0$) $\rightarrow J_{\text{rotor}}, J_{\text{tot}}$ |
| **Test 5** | Command Latency | 500-sample ping loopback $\rightarrow t_{\text{can}}, \tau_{\text{lag}}, t_{\text{total}} = 2.515\text{ ms}$ |
| **Test 6** | Cable-Harness Drag | $0^\circ \leftrightarrow 110^\circ$ sweeps $\rightarrow K_{\text{cable}}, k_{\text{quad}}, \Delta\tau_{\text{hyst}}$ |
| **Test 7** | Cogging & Harmonics | $0.5^\circ\text{/s}$ sweep + spatial FFT $\rightarrow 189\text{th}$ ($A_{189}$) & $324\text{th}$ ($A_{324}$) |
| **Test 8** | High-Current Linearity | Dual torque pulses ($3.5$ vs. $9.0\text{–}10.5\text{ N}\cdot\text{m}$) $\rightarrow$ saturation $\Lambda$ |
| **Test 9** | Backlash & Resonance | Dial indicator + chirp PSD ($0.2\text{–}18\text{ Hz}$) $\rightarrow \delta = 14.70'$, $f_{\text{res}}, K_{\text{mesh}}$ |
| **Test 10** | Thermal Drift | $45^\circ$ hold ($6\text{ N}\cdot\text{m}$, $65^\circ\text{C}$ cutoff) $\rightarrow \tau_{\text{heat}}, \Delta R_{\text{Cu}}\%$ |
| **Test 11** | Sensor Noise | 25 static intervals $\rightarrow \sigma_\theta, \sigma_v = 1.44^\circ\text{/s}, K_{d,\text{max}}$ |

---

## 3. Dual-Tier Digital Twin Synthesis & Verification

1. **White-Box Physics Core:** Integrate the 54-parameter nonlinear ODE at $\Delta t = 1.0\text{ ms}$ (RK4) including gravity, Stribeck/Karnopp friction, cable-harness wrap, 189th/324th harmonics, saturation, and 3-stage FIFO delay.
2. **Nelder–Mead Calibration:** Fit residual friction $(\tau_c, b_v)$ against $15^\circ\text{–}170^\circ$ hardware trajectories.
3. **LPRK Adaptive Grey-Box Layer:** Enable online RLS ($\lambda = 0.998$) for $(\hat{R}_s, \hat{K}_t)$, 3rd-order LESO ($\omega_o = 120\text{ rad/s}$), and Lyapunov-bounded residual MLP ($|\Delta\tau_{\text{nn}}| \le 2.50\text{ N}\cdot\text{m}$).
4. **Cross-Platform Verification:** Replay against 50 random hardware logs ($R^2 \ge 0.985$), run 500-trial Monte Carlo ($\pm 30\%$ uncertainty), and export `URDF`/`MJCF` to **NVIDIA Isaac Sim 4.5.0 / Isaac Lab**.

---

## 4. SPARDC-V3.2 Fusion Control & Hardware Benchmarking

1. **Parameterize by Payload:** Select `0.00 kg` ($b_0 = 39.460$), `2.75 kg` ($b_0 = 3.258$), or `5.25 kg` ($b_0 = 1.808$).
2. **Execute $100\text{ Hz}$ Control Loop:** Run discrete matrix-exponential ARR-LESO, final-12% LuGre friction tapering, velocity-scaled terminal damping ($K_{d,\text{dyn}}$), port-Hamiltonian energy tank ($E_{\text{tank}} > 0.05\text{ J}$), and $15\text{ ms}$ zero-creep hold lock.
3. **Benchmark Suite:** Run 36 quasi-static $\pm 90^\circ$ sweeps + 108 multi-velocity traversals ($20^\circ\text{/s}, 50^\circ\text{/s}, 90^\circ\text{/s}$) and archive `.log`, `.csv`, and `.json` traces.
