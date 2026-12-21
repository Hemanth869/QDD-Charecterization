# Angle Optimization Report: 255.0° (Fixed Tff = -3.00 N·m)
- **Session Timestamp:** `20261102_153517`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 255.0°
- **Fixed Feedforward:** $\tau_{ff} = -3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | -3.0 | 259.00° | -4.00° | 3.1% | 0 | 0.058 N·m | 9.63 N·m | 0.17° | **ITERATING** |
| 02 | 50.0 | 2.80 | -3.0 | 257.99° | -2.99° | 6.5% | 0 | 0.064 N·m | 10.65 N·m | 0.50° | **ITERATING** |
| 03 | 65.0 | 3.10 | -3.0 | 257.16° | -2.16° | 12.5% | 0 | 0.058 N·m | 11.69 N·m | 0.17° | **ITERATING** |
| 04 | 80.0 | 3.40 | -3.0 | 256.83° | -1.83° | 15.6% | 0 | 0.060 N·m | 12.58 N·m | 0.00° | **ITERATING** |
| 05 | 95.0 | 3.70 | -3.0 | 256.49° | -1.49° | 15.6% | 0 | 0.070 N·m | 13.65 N·m | 0.00° | **ITERATING** |
| 06 | 95.0 | 4.10 | -3.0 | 256.49° | -1.49° | 12.5% | 0 | 0.059 N·m | 13.39 N·m | 0.00° | **ITERATING** |
| 07 | 95.0 | 4.50 | -3.0 | 256.49° | -1.49° | 9.4% | 0 | 0.063 N·m | 13.08 N·m | 0.17° | **ITERATING** |
| 08 | 95.0 | 4.80 | -3.0 | 256.49° | -1.49° | 6.3% | 0 | 0.066 N·m | 13.10 N·m | 0.17° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 95.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = -3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $256.49^\circ$
- **Final Error:** $-1.49^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.066\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.17^\circ$