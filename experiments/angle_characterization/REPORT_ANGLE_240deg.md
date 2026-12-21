# Angle Optimization Report: 240.0° (Fixed Tff = -3.00 N·m)
- **Session Timestamp:** `20261102_152438`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 240.0°
- **Fixed Feedforward:** $\tau_{ff} = -3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | -3.0 | 243.52° | -3.52° | 2.1% | 0 | 0.064 N·m | 8.98 N·m | 0.22° | **ITERATING** |
| 02 | 50.0 | 2.80 | -3.0 | 242.47° | -2.47° | 6.3% | 0 | 0.062 N·m | 10.06 N·m | 0.17° | **ITERATING** |
| 03 | 65.0 | 3.10 | -3.0 | 241.80° | -1.80° | 13.3% | 0 | 0.059 N·m | 10.89 N·m | 0.00° | **ITERATING** |
| 04 | 80.0 | 3.40 | -3.0 | 241.46° | -1.46° | 15.6% | 0 | 0.055 N·m | 11.82 N·m | 0.00° | **ITERATING** |
| 05 | 80.0 | 3.80 | -3.0 | 241.46° | -1.46° | 12.5% | 0 | 0.057 N·m | 11.54 N·m | 0.00° | **ITERATING** |
| 06 | 80.0 | 4.20 | -3.0 | 241.46° | -1.46° | 6.2% | 0 | 0.075 N·m | 11.58 N·m | 0.00° | **ITERATING** |
| 07 | 80.0 | 4.60 | -3.0 | 241.46° | -1.46° | 3.1% | 0 | 0.056 N·m | 11.13 N·m | 0.00° | **ITERATING** |
| 08 | 80.0 | 4.80 | -3.0 | 241.46° | -1.46° | 3.1% | 0 | 0.068 N·m | 11.26 N·m | 0.00° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 80.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = -3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $241.46^\circ$
- **Final Error:** $-1.46^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.068\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.00^\circ$