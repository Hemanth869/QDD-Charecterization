# Angle Optimization Report: 330.0° (Fixed Tff = -3.00 N·m)
- **Session Timestamp:** `20261102_155557`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 330.0°
- **Fixed Feedforward:** $\tau_{ff} = -3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | -3.0 | 329.97° | +0.03° | 3.8% | 0 | 0.058 N·m | 5.16 N·m | 0.35° | **ITERATING** |
| 02 | 35.0 | 2.90 | -3.0 | 329.80° | +0.20° | 4.0% | 0 | 0.055 N·m | 4.94 N·m | 0.17° | **ITERATING** |
| 03 | 35.0 | 3.30 | -3.0 | 329.63° | +0.37° | 0.0% | 0 | 0.065 N·m | 5.07 N·m | 0.17° | **ITERATING** |
| 04 | 35.0 | 3.70 | -3.0 | 329.47° | +0.53° | 4.2% | 0 | 0.055 N·m | 4.72 N·m | 0.33° | **ITERATING** |
| 05 | 35.0 | 4.10 | -3.0 | 329.47° | +0.53° | 0.0% | 0 | 0.055 N·m | 4.72 N·m | 0.33° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 35.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.10\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = -3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $329.47^\circ$
- **Final Error:** $+0.53^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.055\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.33^\circ$