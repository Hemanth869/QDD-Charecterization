# Angle Optimization Report: 180.0° (Fixed Tff = 3.00 N·m)
- **Session Timestamp:** `20261102_132639`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 180.0°
- **Fixed Feedforward:** $\tau_{ff} = 3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 184.19° | -4.19° | 2.2% | 0 | 0.050 N·m | 5.92 N·m | 0.17° | **ITERATING** |
| 02 | 50.0 | 2.80 | 3.0 | 182.68° | -2.68° | 10.3% | 0 | 0.061 N·m | 7.07 N·m | 1.00° | **ITERATING** |
| 03 | 65.0 | 3.10 | 3.0 | 181.85° | -1.85° | 18.9% | 0 | 0.064 N·m | 8.46 N·m | 0.67° | **ITERATING** |
| 04 | 80.0 | 3.40 | 3.0 | 181.35° | -1.35° | 22.9% | 0 | 0.048 N·m | 9.09 N·m | 0.33° | **ITERATING** |
| 05 | 80.0 | 3.80 | 3.0 | 181.35° | -1.35° | 20.0% | 0 | 0.058 N·m | 8.46 N·m | 0.33° | **ITERATING** |
| 06 | 80.0 | 4.20 | 3.0 | 181.51° | -1.51° | 13.9% | 0 | 0.063 N·m | 7.98 N·m | 0.50° | **ITERATING** |
| 07 | 95.0 | 4.50 | 3.0 | 181.01° | -1.01° | 21.2% | 0 | 0.063 N·m | 8.13 N·m | 0.17° | **ITERATING** |
| 08 | 95.0 | 4.80 | 3.0 | 181.01° | -1.01° | 17.6% | 0 | 0.066 N·m | 7.65 N·m | 0.17° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 95.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = 3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $181.01^\circ$
- **Final Error:** $-1.01^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.066\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.17^\circ$