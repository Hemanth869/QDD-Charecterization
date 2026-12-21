# Angle Optimization Report: 150.0° (Fixed Tff = +3.00 N·m)
- **Session Timestamp:** `20261102_150629`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 150.0°
- **Fixed Feedforward:** $\tau_{ff} = +3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 148.62° | +1.38° | 2.9% | 0 | 0.068 N·m | 10.52 N·m | 0.33° | **ITERATING** |
| 02 | 50.0 | 2.80 | 3.0 | 148.95° | +1.05° | 12.1% | 0 | 0.070 N·m | 11.87 N·m | 0.17° | **ITERATING** |
| 03 | 50.0 | 3.20 | 3.0 | 148.95° | +1.05° | 5.9% | 0 | 0.059 N·m | 11.58 N·m | 0.17° | **ITERATING** |
| 04 | 50.0 | 3.60 | 3.0 | 148.95° | +1.05° | 2.9% | 0 | 0.063 N·m | 11.28 N·m | 0.17° | **ITERATING** |
| 05 | 50.0 | 4.00 | 3.0 | 148.79° | +1.21° | 0.0% | 0 | 0.068 N·m | 10.98 N·m | 0.00° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 50.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.00\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = +3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $148.79^\circ$
- **Final Error:** $+1.21^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.068\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.00^\circ$