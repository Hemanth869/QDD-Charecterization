# Angle Optimization Report: 75.0° (Fixed Tff = +3.00 N·m)
- **Session Timestamp:** `20261102_143919`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 75.0°
- **Fixed Feedforward:** $\tau_{ff} = +3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 71.47° | +3.53° | 6.5% | 0 | 0.051 N·m | 12.06 N·m | 0.17° | **ITERATING** |
| 02 | 50.0 | 2.80 | 3.0 | 72.47° | +2.53° | 12.9% | 0 | 0.065 N·m | 13.60 N·m | 0.17° | **ITERATING** |
| 03 | 65.0 | 3.10 | 3.0 | 73.14° | +1.86° | 12.5% | 0 | 0.057 N·m | 15.06 N·m | 0.33° | **ITERATING** |
| 04 | 80.0 | 3.40 | 3.0 | 73.31° | +1.69° | 16.7% | 0 | 0.066 N·m | 15.95 N·m | 0.00° | **ITERATING** |
| 05 | 95.0 | 3.70 | 3.0 | 73.47° | +1.53° | 20.0% | 0 | 0.067 N·m | 16.56 N·m | 0.00° | **ITERATING** |
| 06 | 110.0 | 4.00 | 3.0 | 73.64° | +1.36° | 20.7% | 0 | 0.067 N·m | 17.58 N·m | 0.17° | **ITERATING** |
| 07 | 110.0 | 4.40 | 3.0 | 73.64° | +1.36° | 17.2% | 0 | 0.062 N·m | 16.88 N·m | 0.00° | **ITERATING** |
| 08 | 110.0 | 4.80 | 3.0 | 73.64° | +1.36° | 13.8% | 0 | 0.072 N·m | 17.08 N·m | 0.00° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 110.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = +3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $73.64^\circ$
- **Final Error:** $+1.36^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.072\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.00^\circ$