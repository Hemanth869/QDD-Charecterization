# Distributed Joint Intelligence Node: Empirical Characterization, Digital Twin Modeling, and Gain Optimization of the GIM8115-9 Actuator

**Senior Design Project (2026–2027)**  
Department of Electronics and Communication Engineering, **KLE Technological University, Hubballi**

- **Team:** Praneeth Murali (`01FE23BEC209`), Parth Sugane (`01FE23BEC196`), Hemanth D (`01FE23BEC208`)
- **KLE Tech Mentors:** Dr. P. C. Nissamgoudar, Prof. Supriya V. Katwe
- **Industry Mentors (Havells):** Mr. Vivek Gupta, Mr. Digvijay Reddy

---

## Overview

High-torque Quasi-Direct Drive (QDD) brushless actuators are foundational to agile legged robots and collaborative manipulators, yet closed-loop deployment over a CAN/CAN-FD bus is degraded by unmodeled planetary stiction, torque harmonics, cable-harness drag, transport delays, and wide payload-inertia shifts.

This repository contains the empirical characterization datasets, system identification logs, dual-tier Digital Twin models, and **SPARDC-V3.2 Fusion** controller artifacts for a **Distributed Joint Intelligence Node** built around the **Steadywin GIM8115-9** QDD actuator operating over a 1 Mbps MIT-protocol CAN interface.

### Three Core Engineering Pillars

1. **Whole System Identification & 54-Parameter Characterization (V1 & Phase-02 V2)**
   - Resolved a **39.25% legacy torque-scaling error** (`MIT-Cheetah` $K_{T,\text{GR}} = 1.50\text{ N}\cdot\text{m/A}$ vs. calibrated `delta` profile $K_{T,\text{GR}} = 2.47\text{ N}\cdot\text{m/A}$, scaling ratio `1.64606`).
   - Extracted a consolidated **54-parameter electromechanical register** across 11 domains: inertia ($0.0253\text{–}0.5531\text{ kg}\cdot\text{m}^2$, $21.8\times$ span), Stribeck–Karnopp friction ($\tau_s = 0.5159\text{–}0.5448\text{ N}\cdot\text{m}$), cable-harness drag ($K_{\text{cable}} = 5.4497\text{ N}\cdot\text{m/rad}$), 189th/324th-order harmonics, magnetic saturation ($> 10\text{ N}\cdot\text{m}$), planetary backlash ($14.70\text{ arcmin} / 0.245^\circ$), and $2.515\text{ ms}$ total dispatch-to-rotor latency.

2. **Dual-Tier Adaptive Digital Twin (White-Box + LPRK Grey-Box)**
   - **Phase-02 White-Box Core:** $1\text{ kHz}$ 4th-order Runge–Kutta (RK4) physics engine modeling rigid-body inertia, gravity, Stribeck/Karnopp friction, cable-harness hysteresis, spatial harmonics, and saturation.
   - **LPRK Adaptive Grey-Box Layer:** Couples online Recursive Least Squares (RLS, $\lambda = 0.998$) thermal/flux tracking ($\hat{R}_s, \hat{K}_t$), a 3rd-order Linear Extended State Observer (LESO, $\omega_o = 120\text{ rad/s}$), and a Lyapunov-bounded residual MLP ($|\Delta \tau_{\text{nn}}| \le 2.50\text{ N}\cdot\text{m}$).
   - **Cross-Platform Verification:** Validated against 50 random hardware logs ($R^2 = 0.9912$ settling position, $R^2 = 0.9856$ holding torque), 500-trial Monte Carlo domain randomization ($\pm 30\%$ perturbations, **0.0% failure rate**), Bode stability ($45.9^\circ$ phase margin), and **NVIDIA Isaac Sim 4.5.0 / Isaac Lab** (`URDF`/`MJCF`).

3. **Unified SPARDC-V3.2 Fusion Gain-Optimization Controller**
   - Integrates a discrete matrix-exponential **ARR-LESO** ($z = e^{-\omega_o \Delta t}$) with a 16-slot delay-compensation ring buffer, terminal deceleration LuGre friction tapering (final 12%), velocity-scaled terminal dynamic damping ($K_{d,\text{dyn}}$ up to $6.50\text{ N}\cdot\text{m}\cdot\text{s/rad}$), a port-Hamiltonian virtual energy tank ($E_{\text{tank}} > 0.05\text{ J}$), and a dual-zone micro-integrator with a $15\text{ ms}$ zero-creep hold lock.
   - Ported to zero-allocation **C99** ($< 12\ \mu\text{s}$ loop execution) targeting **STM32G474** FDCAN hardware.

---

## Hardware & Bench Specifications

| Parameter | Specification |
|---|---|
| **Actuator** | Steadywin GIM8115-9 (SDC303 / GDM810 FOC Driver) |
| **Gear Reduction** | $9:1$ single-stage planetary steel gearhead ($15\text{ arcmin}$ backlash) |
| **Power & Current Envelope** | $24\text{ V}_{\text{DC}}$ bench supply, $\pm 15\text{ A}$ bidirectional ($\pm 37.05\text{ N}\cdot\text{m}$ peak) |
| **Torque Constant ($K_{T,\text{GR}}$)** | $2.47\text{ N}\cdot\text{m/A}$ (`delta` profile; motor-frame $K_t = 0.2744\text{ N}\cdot\text{m/A}$) |
| **Encoder & Pole Pairs** | 14-bit magnetic encoder ($16,384\text{ counts/rev}$), 21 pole pairs |
| **CAN Interface** | Waveshare USB-CAN-FD-B (`fdb0`, 1 Mbps MIT-protocol) |
| **Pendulum Rig** | Aluminum lever ($L = 0.380\text{ m}$, $0.215\text{ kg}$), payloads $0.00\text{–}5.25\text{ kg}$ at $r_p = 0.320\text{ m}$ |

---

## Key Hardware Benchmark Results (SPARDC-V3.2 Fusion, $N = 144$ Runs)

Across 144 physical roundtrip runs (36 quasi-static $\pm 90^\circ$ sweeps + 108 multi-velocity traversals at $20^\circ\text{/s}$, $50^\circ\text{/s}$, and $90^\circ\text{/s}$):

| Payload Tier | Inertia $J$ ($\text{kg}\cdot\text{m}^2$) | Runs ($N$) | Steady-State MAE | Mean Settle $t_s$ | Peak $\|\tau_{\text{hold}}\|$ | Sub-$0.10^\circ$ Pass Rate |
|---|---|---|---|---|---|---|
| **Bare Lever (0.00 kg)** | 0.0253 | 48 | $0.0592^\circ$ | $1.584\text{ s}$ | $0.794\text{ N}\cdot\text{m}$ | 42/48 (87.5%) |
| **Nominal Stance (2.75 kg)** | 0.3069 | 48 | $0.0467^\circ$ | $2.592\text{ s}$ | $8.889\text{ N}\cdot\text{m}$ | 44/48 (91.7%) |
| **Heavy Payload (5.25 kg)** | 0.5531 | 48 | $0.0579^\circ$ | $2.828\text{ s}$ | $17.652\text{ N}\cdot\text{m}$ | 39/48 (81.3%) |
| **Consolidated Total** | **0.025–0.553** | **144** | **$0.0546^\circ$** | **$2.335\text{ s}$** | **Up to $17.652\text{ N}\cdot\text{m}$** | **125/144 (86.8%)** |

---

## Repository Structure

```text
.
├── EXECUTION.md                      # Quick-start execution commands for Digital Twin & hardware
├── controllers/
│   └── sp_adrc/                      # SP-ADRC / SPARDC controller, digital twin models, & benchmarks
│       ├── sp_adrc_controller.py     # Core SP-ADRC controller implementation
│       ├── adrc_ctrl.py              # ADRC control loop & utilities
│       ├── advanced_robust_digital_twin.py
│       ├── model2_actuator_simulation.py
│       ├── master_digital_twin_model.json
│       ├── motor_home.json           # Persisted plumb zero-offset calibration
│       ├── run_sp_adrc_hardware_suite.py
│       └── benchmark_*.py            # Multi-payload & CTC vs. SP-ADRC benchmarks
├── docs/
│   ├── COMPREHENSIVE_SYSTEM_IDENTIFICATION_REPORT.pdf
│   ├── DIGITAL_TWIN_AND_CONTROL_OPTIMIZATION_GUIDE.md
│   ├── PROCEDURE.md                  # End-to-end characterization, Digital Twin & SPARDC-V3.2 procedure
│   └── evaluating the digital twin.pdf
├── experiments/
│   ├── angle_characterization/       # Angle-by-angle characterization CSVs & reports (0°–330°)
│   ├── ziegler_nichols/              # Ziegler-Nichols PID tuning docs, scripts, and logs
│   └── ziegler_nichols_without_Tff/  # Ziegler-Nichols tuning without feedforward torque
├── logs/
│   ├── ctc_validation/               # Computed Torque Control (CTC) hardware validation logs & reports
│   └── execution/                    # Mode optimized/unoptimized execution logs
└── results/
    └── comparison_graphs/            # Position & torque comparison plots (graph1–graph6) & metrics
```

---

## Safety & Real-Time Fault Diagnostics

The LPRK Adaptive layer monitors actuator health in real time against the following thresholds:

| Condition | Estimator | Threshold | Automated Action |
|---|---|---|---|
| **Winding Overheating** | RLS $\hat{R}_s(t)$ | $> 0.250\ \Omega$ ($+35\%$) | Throttle current limit by 40% |
| **Rotor Demagnetization** | RLS $\hat{K}_t(t)$ | $< 2.15\text{ N}\cdot\text{m/A}$ | Maintenance alarm + speed cap |
| **Mechanical Snag** | LESO $\|\hat{\tau}_{\text{dist}}\|$ | $> 3.50\text{ N}\cdot\text{m}$ ($\theta \le 90^\circ$) | Controlled smooth zero abort |
| **Gearbox Tooth Wear** | MLP $\|\Delta\tau_{\text{nn}}\|$ | $> 1.80\text{ N}\cdot\text{m}$ persistent | Log backlash offset update |
