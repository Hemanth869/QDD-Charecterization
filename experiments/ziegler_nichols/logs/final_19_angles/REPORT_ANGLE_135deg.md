# Angle Optimization Report: 135.0° (Fixed Tff = +3.00 N·m)
- **Session Timestamp:** `20261102_145912`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 135.0°
- **Fixed Feedforward:** $\tau_{ff} = +3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 132.25° | +2.75° | 0.0% | 0 | 0.047 N·m | 12.17 N·m | 0.50° | **ITERATING** |
| 02 | 50.0 | 2.50 | 3.0 | 133.09° | +1.91° | 11.8% | 0 | 0.057 N·m | 13.56 N·m | 0.33° | **ITERATING** |
| 03 | 65.0 | 2.80 | 3.0 | 133.42° | +1.58° | 18.2% | 0 | 0.057 N·m | 14.95 N·m | 0.00° | **ITERATING** |
| 04 | 80.0 | 3.10 | 3.0 | 133.59° | +1.41° | 22.6% | 0 | 0.058 N·m | 15.91 N·m | 0.00° | **ITERATING** |
| 05 | 80.0 | 3.50 | 3.0 | 133.59° | +1.41° | 15.6% | 0 | 0.057 N·m | 15.51 N·m | 0.00° | **ITERATING** |
| 06 | 80.0 | 3.90 | 3.0 | 133.59° | +1.41° | 12.5% | 0 | 0.052 N·m | 15.08 N·m | 0.00° | **ITERATING** |
| 07 | 80.0 | 4.30 | 3.0 | 133.59° | +1.41° | 9.4% | 0 | 0.056 N·m | 14.65 N·m | 0.00° | **ITERATING** |
| 08 | 80.0 | 4.70 | 3.0 | 133.59° | +1.41° | 6.2% | 0 | 0.067 N·m | 15.25 N·m | 0.00° | **ITERATING** |
| 09 | 80.0 | 4.80 | 3.0 | 133.59° | +1.41° | 3.1% | 0 | 0.067 N·m | 14.32 N·m | 0.00° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 80.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = +3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $133.59^\circ$
- **Final Error:** $+1.41^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.067\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.00^\circ$