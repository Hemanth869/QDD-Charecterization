# Angle Optimization Report: 300.0° (Fixed Tff = -3.00 N·m)
- **Session Timestamp:** `20261102_154035`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 300.0°
- **Fixed Feedforward:** $\tau_{ff} = -3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | -3.0 | 302.58° | -2.58° | 3.4% | 0 | 0.053 N·m | 8.13 N·m | 0.33° | **ITERATING** |
| 02 | 50.0 | 2.80 | -3.0 | 301.75° | -1.75° | 10.3% | 0 | 0.056 N·m | 9.17 N·m | 0.17° | **ITERATING** |
| 03 | 65.0 | 3.10 | -3.0 | 301.24° | -1.24° | 16.7% | 0 | 0.052 N·m | 10.50 N·m | 0.00° | **ITERATING** |
| 04 | 65.0 | 3.50 | -3.0 | 301.24° | -1.24° | 10.7% | 0 | 0.052 N·m | 9.83 N·m | 0.00° | **ITERATING** |
| 05 | 65.0 | 3.90 | -3.0 | 301.24° | -1.24° | 7.1% | 0 | 0.060 N·m | 9.72 N·m | 0.00° | **ITERATING** |
| 06 | 65.0 | 4.30 | -3.0 | 301.24° | -1.24° | 3.3% | 0 | 0.073 N·m | 9.52 N·m | 0.00° | **ITERATING** |
| 07 | 65.0 | 4.70 | -3.0 | 301.24° | -1.24° | 0.0% | 0 | 0.096 N·m | 9.65 N·m | 0.00° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 65.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.70\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = -3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $301.24^\circ$
- **Final Error:** $-1.24^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.096\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.00^\circ$