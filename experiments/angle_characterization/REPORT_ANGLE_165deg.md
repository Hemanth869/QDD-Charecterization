# Angle Optimization Report: 165.0° (Fixed Tff = +3.00 N·m)
- **Session Timestamp:** `20261102_150857`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 165.0°
- **Fixed Feedforward:** $\tau_{ff} = +3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 165.65° | -0.65° | 2.8% | 0 | 0.055 N·m | 8.26 N·m | 0.50° | **ITERATING** |
| 02 | 35.0 | 2.90 | 3.0 | 165.48° | -0.48° | 0.0% | 0 | 0.053 N·m | 8.05 N·m | 0.00° | **ITERATING** |
| 03 | 35.0 | 3.30 | 3.0 | 165.15° | -0.15° | 0.0% | 0 | 0.059 N·m | 8.00 N·m | 0.50° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 35.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 3.30\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = +3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $165.15^\circ$
- **Final Error:** $-0.15^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.059\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.50^\circ$