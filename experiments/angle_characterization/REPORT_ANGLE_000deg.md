# Angle Optimization Report: 0.0° (Fixed Tff = 3.00 N·m)
- **Session Timestamp:** `20261102_131837`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 0.0°
- **Fixed Feedforward:** $\tau_{ff} = 3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **ITERATING**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 2.92° | -2.92° | 2.1% | 0 | 0.053 N·m | 0.94 N·m | 0.59° | **ITERATING** |
| 02 | 50.0 | 2.80 | 3.0 | 2.17° | -2.17° | 3.6% | 0 | 0.059 N·m | 1.23 N·m | 0.33° | **ITERATING** |
| 03 | 65.0 | 3.10 | 3.0 | 1.84° | -1.84° | 0.0% | 0 | 0.057 N·m | 1.81 N·m | 0.00° | **ITERATING** |
| 04 | 80.0 | 3.40 | 3.0 | 1.50° | -1.50° | 0.0% | 0 | 0.063 N·m | 1.64 N·m | 0.00° | **ITERATING** |
| 05 | 95.0 | 3.70 | 3.0 | 1.17° | -1.17° | 3.3% | 0 | 0.064 N·m | 2.12 N·m | 0.00° | **ITERATING** |
| 06 | 95.0 | 4.10 | 3.0 | 1.17° | -1.17° | 3.3% | 0 | 0.063 N·m | 1.21 N·m | 0.00° | **ITERATING** |
| 07 | 95.0 | 4.50 | 3.0 | 1.17° | -1.17° | 3.3% | 0 | 0.070 N·m | 1.01 N·m | 0.00° | **ITERATING** |
| 08 | 95.0 | 4.80 | 3.0 | 1.17° | -1.17° | 3.3% | 0 | 0.126 N·m | 1.86 N·m | 0.00° | **ITERATING** |
| 09 | 95.0 | 4.80 | 3.0 | 1.17° | -1.17° | 3.3% | 0 | 0.095 N·m | 1.03 N·m | 0.00° | **ITERATING** |
| 10 | 95.0 | 4.80 | 3.0 | 1.17° | -1.17° | 3.3% | 0 | 0.106 N·m | 1.34 N·m | 0.00° | **ITERATING** |
| 11 | 95.0 | 4.80 | 3.0 | 1.17° | -1.17° | 3.3% | 0 | 0.109 N·m | 1.29 N·m | 0.00° | **ITERATING** |
| 12 | 95.0 | 4.80 | 3.0 | 1.17° | -1.17° | 3.3% | 0 | 0.078 N·m | 2.07 N·m | 0.00° | **ITERATING** |

---

## Locked Gains for this Angle

- **$K_p^* = 95.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 3.70\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = 3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $1.17^\circ$
- **Final Error:** $-1.17^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.064\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.00^\circ$