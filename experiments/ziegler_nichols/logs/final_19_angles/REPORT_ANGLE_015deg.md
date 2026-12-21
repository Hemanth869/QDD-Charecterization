# Angle Optimization Report: 15.0° (Fixed Tff = +3.00 N·m)
- **Session Timestamp:** `20261102_135100`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 15.0°
- **Fixed Feedforward:** $\tau_{ff} = +3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 16.87° | -1.87° | 11.1% | 0 | 0.055 N·m | 5.22 N·m | 0.33° | **ITERATING** |
| 02 | 50.0 | 2.80 | 3.0 | 16.20° | -1.20° | 14.3% | 0 | 0.055 N·m | 6.16 N·m | 0.00° | **ITERATING** |
| 03 | 50.0 | 3.20 | 3.0 | 16.20° | -1.20° | 10.7% | 0 | 0.056 N·m | 5.90 N·m | 0.00° | **ITERATING** |
| 04 | 50.0 | 3.60 | 3.0 | 16.03° | -1.03° | 11.1% | 0 | 0.055 N·m | 5.72 N·m | 0.01° | **ITERATING** |
| 05 | 50.0 | 4.00 | 3.0 | 16.20° | -1.20° | 7.1% | 0 | 0.060 N·m | 5.09 N·m | 0.00° | **ITERATING** |
| 06 | 50.0 | 4.40 | 3.0 | 16.20° | -1.20° | 7.1% | 0 | 0.067 N·m | 4.68 N·m | 0.00° | **ITERATING** |
| 07 | 50.0 | 4.80 | 3.0 | 16.20° | -1.20° | 3.6% | 0 | 0.089 N·m | 4.07 N·m | 0.17° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 50.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = +3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $16.20^\circ$
- **Final Error:** $-1.20^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.089\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.17^\circ$