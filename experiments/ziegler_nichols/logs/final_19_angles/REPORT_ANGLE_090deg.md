# Angle Optimization Report: 90.0° (Fixed Tff = 3.00 N·m)
- **Session Timestamp:** `20261102_132236`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 90.0°
- **Fixed Feedforward:** $\tau_{ff} = 3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 85.83° | +4.17° | 6.1% | 0 | 0.065 N·m | 13.02 N·m | 0.17° | **ITERATING** |
| 02 | 50.0 | 2.80 | 3.0 | 87.17° | +2.83° | 6.5% | 0 | 0.059 N·m | 13.97 N·m | 0.33° | **ITERATING** |
| 03 | 65.0 | 3.10 | 3.0 | 87.67° | +2.33° | 10.3% | 0 | 0.060 N·m | 15.12 N·m | 0.08° | **ITERATING** |
| 04 | 80.0 | 3.40 | 3.0 | 88.00° | +2.00° | 17.2% | 0 | 0.059 N·m | 16.51 N·m | 0.17° | **ITERATING** |
| 05 | 95.0 | 3.70 | 3.0 | 88.34° | +1.66° | 16.7% | 0 | 0.068 N·m | 17.69 N·m | 0.16° | **ITERATING** |
| 06 | 110.0 | 4.00 | 3.0 | 88.50° | +1.50° | 17.2% | 0 | 0.058 N·m | 18.21 N·m | 0.00° | **ITERATING** |
| 07 | 110.0 | 4.40 | 3.0 | 88.50° | +1.50° | 13.8% | 0 | 0.061 N·m | 17.82 N·m | 0.00° | **ITERATING** |
| 08 | 110.0 | 4.80 | 3.0 | 88.50° | +1.50° | 10.3% | 0 | 0.066 N·m | 17.45 N·m | 0.00° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 110.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = 3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $88.50^\circ$
- **Final Error:** $+1.50^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.066\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.00^\circ$