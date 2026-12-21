# Angle Optimization Report: 120.0° (Fixed Tff = +3.00 N·m)
- **Session Timestamp:** `20261102_144724`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 120.0°
- **Fixed Feedforward:** $\tau_{ff} = +3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 116.06° | +3.94° | 2.9% | 0 | 0.050 N·m | 13.45 N·m | 0.33° | **ITERATING** |
| 02 | 50.0 | 2.80 | 3.0 | 117.38° | +2.62° | 6.0% | 0 | 0.058 N·m | 14.49 N·m | 0.33° | **ITERATING** |
| 03 | 65.0 | 3.10 | 3.0 | 117.89° | +2.11° | 12.1% | 0 | 0.068 N·m | 15.62 N·m | 0.17° | **ITERATING** |
| 04 | 80.0 | 3.40 | 3.0 | 118.23° | +1.77° | 15.6% | 0 | 0.073 N·m | 17.10 N·m | 0.11° | **ITERATING** |
| 05 | 95.0 | 3.70 | 3.0 | 118.39° | +1.61° | 19.4% | 0 | 0.057 N·m | 17.62 N·m | 0.00° | **ITERATING** |
| 06 | 110.0 | 4.00 | 3.0 | 118.56° | +1.44° | 20.0% | 0 | 0.068 N·m | 18.62 N·m | 0.00° | **ITERATING** |
| 07 | 110.0 | 4.40 | 3.0 | 118.56° | +1.44° | 16.7% | 0 | 0.062 N·m | 18.27 N·m | 0.00° | **ITERATING** |
| 08 | 110.0 | 4.80 | 3.0 | 118.56° | +1.44° | 12.9% | 0 | 0.080 N·m | 17.90 N·m | 0.00° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 110.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = +3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $118.56^\circ$
- **Final Error:** $+1.44^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.080\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.00^\circ$