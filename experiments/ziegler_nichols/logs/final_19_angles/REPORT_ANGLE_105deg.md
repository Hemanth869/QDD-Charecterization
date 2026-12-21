# Angle Optimization Report: 105.0° (Fixed Tff = +3.00 N·m)
- **Session Timestamp:** `20261102_144213`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 105.0°
- **Fixed Feedforward:** $\tau_{ff} = +3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 100.69° | +4.31° | 3.1% | 0 | 0.055 N·m | 13.39 N·m | 0.50° | **ITERATING** |
| 02 | 50.0 | 2.80 | 3.0 | 102.03° | +2.97° | 6.1% | 0 | 0.058 N·m | 14.80 N·m | 0.50° | **ITERATING** |
| 03 | 65.0 | 3.10 | 3.0 | 102.70° | +2.30° | 9.4% | 0 | 0.060 N·m | 16.17 N·m | 0.33° | **ITERATING** |
| 04 | 80.0 | 3.40 | 3.0 | 102.86° | +2.14° | 19.4% | 0 | 0.073 N·m | 17.47 N·m | 0.00° | **ITERATING** |
| 05 | 95.0 | 3.70 | 3.0 | 103.20° | +1.80° | 20.0% | 0 | 0.058 N·m | 18.38 N·m | 0.00° | **ITERATING** |
| 06 | 110.0 | 4.00 | 3.0 | 103.36° | +1.64° | 20.0% | 0 | 0.054 N·m | 19.55 N·m | 0.17° | **ITERATING** |
| 07 | 125.0 | 4.30 | 3.0 | 103.53° | +1.47° | 20.0% | 0 | 0.059 N·m | 19.99 N·m | 0.17° | **ITERATING** |
| 08 | 125.0 | 4.70 | 3.0 | 103.53° | +1.47° | 16.7% | 0 | 0.058 N·m | 19.40 N·m | 0.17° | **ITERATING** |
| 09 | 125.0 | 4.80 | 3.0 | 103.53° | +1.47° | 16.7% | 0 | 0.068 N·m | 20.12 N·m | 0.13° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 125.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = +3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $103.53^\circ$
- **Final Error:** $+1.47^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.068\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.13^\circ$