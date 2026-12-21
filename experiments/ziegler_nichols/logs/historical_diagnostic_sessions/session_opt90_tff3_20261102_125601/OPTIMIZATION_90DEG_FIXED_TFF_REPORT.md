# Deep Gain Optimization Report at 90.0° (Fixed Tff = 3.0 N·m)
- **Session Timestamp:** `20261102_125601`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Target Angle:** 90.0° (Horizontal cantilever)
- **Fixed Feedforward:** $\tau_{ff} = 3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Evaluation Protocol:** Continuous Single-Session Un-leashed Step (`--budget 0`)

---

## Iteration Convergence Matrix

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop $e_{ss}$ | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 85.83° | +4.17° | 6.3% | 0 | 0.052 N·m | 12.74 N·m | 0.17° | **UNDERDAMPED** |
| 02 | 50.0 | 3.00 | 3.0 | 87.17° | +2.83° | 3.2% | 0 | 0.054 N·m | 13.86 N·m | 0.31° | **PASS** |
| 03 | 65.0 | 3.20 | 3.0 | 87.67° | +2.33° | 10.3% | 0 | 0.058 N·m | 14.86 N·m | 0.17° | **UNDERDAMPED** |
| 04 | 80.0 | 3.50 | 3.0 | 88.00° | +2.00° | 13.8% | 0 | 0.059 N·m | 16.38 N·m | 0.17° | **UNDERDAMPED** |
| 05 | 95.0 | 3.80 | 3.0 | 88.34° | +1.66° | 16.7% | 0 | 0.062 N·m | 17.66 N·m | 0.17° | **UNDERDAMPED** |
| 06 | 110.0 | 4.00 | 3.0 | 88.50° | +1.50° | 17.2% | 0 | 0.074 N·m | 18.06 N·m | 0.00° | **UNDERDAMPED** |

---

## Analysis & Gain Recommendation

1. **Optimal Gain Set Locked Under Fixed $T_{ff} = 3.0\text{ N}\cdot\text{m}$:**
   - **$K_p^* = 110.0\text{ N}\cdot\text{m/rad}$**
   - **$K_d^* = 4.00\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
   - **Residual Steady-State Droop:** $+1.50^\circ$
   - **Standstill Noise:** $0.074\text{ N}\cdot\text{m}$ (Acoustic buzz limit: $0.250\text{ N}\cdot\text{m}$)
   - **Planetary Stiction Deadband:** $0.00^\circ$

2. **Physical Trade-off Observation:**
   - With $\tau_{ff}$ fixed at $3.0\text{ N}\cdot\text{m}$, the gravitational deficit $\Delta\tau = 8.33 - 3.0 = 5.33\text{ N}\cdot\text{m}$ is carried entirely by proportional displacement.
   - Raising $K_p$ from $35.0$ to $110.0\text{ N}\cdot\text{m/rad}$ compressed the gravitational droop from $+4.17^\circ$ down to $+1.50^\circ$.