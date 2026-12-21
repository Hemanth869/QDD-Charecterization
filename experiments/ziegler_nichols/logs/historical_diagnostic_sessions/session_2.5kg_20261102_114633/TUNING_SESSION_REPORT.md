# Hardware-in-the-Loop Tuning Session Report
### Automated Actuator Optimization Session: `2.5kg` Payload
- **Session Timestamp:** `20261102_114633`
- **Session Archive Directory:** `actuator_sdk_share/applications/logs/session_2.5kg_20261102_114633`
- **Trajectory Budget:** `--budget 0` (unleashed true Heaviside step response)
- **Feedforward Strategy:** Fixed $\tau_{ff} = 3.00\text{ N}\cdot\text{m}$ for $2.5\text{ kg}$ at $30^\circ$
- **Optimization Criteria:** Critical damping ($\zeta \approx 1.0$), OS $\le 2.0\%$, Ringing $N_{ring} \le 1$, Noise $\sigma_\tau \le 0.25\text{ N}\cdot\text{m}$

---

## 1. Chronological Test Execution Matrix

| # | Phase | Test Identifier | $K_p$ | $K_d$ | $T_{ff}$ | Target | Peak | %OS | Droop | Noise $\sigma_\tau$ | Peak Torque | Diagnosis / Action | Archived Log |
|---|---|---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|---|---|
| 01 | Phase1_KuSearch | `step1` | 15.0 | 0.00 | 0.00 | 15.0° | 15.03° | 0.3% | +2.93° | 0.054 N·m | 6.31 N·m | **SUSTAINED_OSCILLATION** (Locked Ku=15.0, Tu=0.150s) | [`01_Phase1_KuSearch_step1_Kp15.0_Kd0.00_Tff0.0.log`](01_Phase1_KuSearch_step1_Kp15.0_Kd0.00_Tff0.0.log) |
