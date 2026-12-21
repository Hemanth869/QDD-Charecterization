# Angle Optimization Report: 270.0° (Fixed Tff = -3.00 N·m)
- **Session Timestamp:** `20261102_133436`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 270.0°
- **Fixed Feedforward:** $\tau_{ff} = -3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | -3.0 | 273.86° | -3.86° | 0.0% | 0 | 0.059 N·m | 9.48 N·m | 0.17° | **ITERATING** |
| 02 | 50.0 | 2.80 | -3.0 | 272.69° | -2.69° | 6.3% | 0 | 0.067 N·m | 10.59 N·m | 0.33° | **ITERATING** |
| 03 | 65.0 | 3.10 | -3.0 | 272.02° | -2.02° | 12.5% | 0 | 0.058 N·m | 11.45 N·m | 0.17° | **ITERATING** |
| 04 | 80.0 | 3.40 | -3.0 | 271.52° | -1.52° | 16.1% | 0 | 0.065 N·m | 12.37 N·m | 0.01° | **ITERATING** |
| 05 | 95.0 | 3.70 | -3.0 | 271.19° | -1.19° | 20.0% | 0 | 0.059 N·m | 13.45 N·m | 0.00° | **ITERATING** |
| 06 | 95.0 | 4.10 | -3.0 | 271.19° | -1.19° | 16.7% | 0 | 0.062 N·m | 13.32 N·m | 0.00° | **ITERATING** |
| 07 | 95.0 | 4.50 | -3.0 | 271.35° | -1.35° | 6.5% | 0 | 0.067 N·m | 13.13 N·m | 0.17° | **ITERATING** |
| 08 | 95.0 | 4.80 | -3.0 | 271.35° | -1.35° | 6.5% | 0 | 0.061 N·m | 12.87 N·m | 0.17° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 95.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = -3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $271.35^\circ$
- **Final Error:** $-1.35^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.061\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.17^\circ$