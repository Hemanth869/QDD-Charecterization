# Angle Optimization Report: 210.0° (Fixed Tff = -3.00 N·m)
- **Session Timestamp:** `20261102_152324`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 210.0°
- **Fixed Feedforward:** $\tau_{ff} = -3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | -3.0 | 210.90° | -0.90° | 0.0% | 0 | 0.058 N·m | 5.96 N·m | 0.33° | **ITERATING** |
| 02 | 35.0 | 2.90 | -3.0 | 210.57° | -0.57° | 0.0% | 0 | 0.056 N·m | 5.74 N·m | 0.17° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 35.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 2.90\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = -3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $210.57^\circ$
- **Final Error:** $-0.57^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.056\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.17^\circ$