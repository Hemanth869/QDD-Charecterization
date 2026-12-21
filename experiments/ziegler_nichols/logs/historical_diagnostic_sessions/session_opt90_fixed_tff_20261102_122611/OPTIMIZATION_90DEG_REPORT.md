# Deep Parameter Optimization Report (90° Horizontal Cantilever)
### Rigorous Iterative Tuning with Strictly Fixed $\tau_{ff} = 3.50\text{ N}\cdot\text{m}$
- **Session Timestamp:** `20261102_122611`
- **Target Position:** `$90.0^\circ$` (Maximum Gravitational Moment)
- **Feedforward Strategy:** $\tau_{ff}$ is strictly **FIXED at $3.50\text{ N}\cdot\text{m}$** throughout all iterations.
- **Active Search Space:** Proportional Stiffness ($K_p$), Derivative Damping ($K_d$), Approach Speed ($v$).
- **Success Criteria:** Minimize droop $e_{ss}$ via $K_p$ stiffness while maintaining critical damping ($\%OS \le 2.0\%$, $N_{ring} \le 1$) and zero acoustic chatter ($\sigma_\tau \le 0.25\text{ N}\cdot\text{m}$).

---

## 1. Iterative Progression Table

| Iter | Commanded $K_p$ | Commanded $K_d$ | Speed | Settled Position | Droop ($e_{ss}$) | Overshoot (%OS) | Ringing | Torque Noise $\sigma_\tau$ | Holding Torque | Action / Diagnosis |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|---|
| 01 |  35.0 | 2.50 | 20.0°/s |  86.00° | +4.00° |  0.0% | 0 | 0.055 N·m | +8.69 N·m | Droop +4.00° > 0.8° with zero OS -> Raising Kp (+10.0) to improve stiffness |
| 02 |  45.0 | 2.65 | 20.0°/s |  87.00° | +3.00° |  0.0% | 0 | 0.057 N·m | +8.53 N·m | Droop +3.00° > 0.8° with zero OS -> Raising Kp (+10.0) to improve stiffness |
| 03 |  55.0 | 2.80 | 20.0°/s |  87.50° | +2.50° |  0.0% | 0 | 0.061 N·m | +8.37 N·m | Droop +2.50° > 0.8° with zero OS -> Raising Kp (+10.0) to improve stiffness |
| 04 |  65.0 | 2.95 | 20.0°/s |  87.84° | +2.16° |  0.0% | 0 | 0.062 N·m | +8.62 N·m | Droop +2.16° > 0.8° with zero OS -> Raising Kp (+10.0) to improve stiffness |
| 05 |  75.0 | 3.10 | 20.0°/s |  87.84° | +2.16° |  0.0% | 0 | 0.056 N·m | +8.93 N·m | Droop +2.16° > 0.8° with zero OS -> Raising Kp (+10.0) to improve stiffness |
| 06 |  85.0 | 3.25 | 20.0°/s |  88.00° | +2.00° |  0.0% | 0 | 0.060 N·m | +9.06 N·m | Droop +2.00° > 0.8° with zero OS -> Raising Kp (+10.0) to improve stiffness |
