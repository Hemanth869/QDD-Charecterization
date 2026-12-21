# Angle Optimization Report: 30.0° (Fixed Tff = +3.00 N·m)
- **Session Timestamp:** `20261102_135251`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 30.0°
- **Fixed Feedforward:** $\tau_{ff} = +3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 30.39° | -0.39° | 3.4% | 0 | 0.060 N·m | 6.81 N·m | 0.50° | **ITERATING** |
| 02 | 35.0 | 2.90 | 3.0 | 30.39° | -0.39° | 0.0% | 0 | 0.061 N·m | 6.85 N·m | 0.17° | **ITERATING** |
| 03 | 35.0 | 3.30 | 3.0 | 30.22° | -0.22° | 0.0% | 0 | 0.062 N·m | 6.79 N·m | 0.00° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 35.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 3.30\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = +3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $30.22^\circ$
- **Final Error:** $-0.22^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.062\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.00^\circ$