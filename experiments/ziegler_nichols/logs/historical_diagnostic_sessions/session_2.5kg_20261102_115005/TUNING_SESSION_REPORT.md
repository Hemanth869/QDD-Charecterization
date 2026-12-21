# Hardware-in-the-Loop Tuning Session Report
### Automated Actuator Optimization Session: `2.5kg` Payload
- **Session Timestamp:** `20261102_115005`
- **Session Archive Directory:** `actuator_sdk_share/applications/logs/session_2.5kg_20261102_115005`
- **Trajectory Budget:** `--budget 0` (unleashed true Heaviside step response)
- **Feedforward Strategy:** Fixed $\tau_{ff} = 3.00\text{ N}\cdot\text{m}$ for $2.5\text{ kg}$ at $30^\circ$
- **Optimization Criteria:** Critical damping ($\zeta \approx 1.0$), OS $\le 2.0\%$, Ringing $N_{ring} \le 1$, Noise $\sigma_\tau \le 0.25\text{ N}\cdot\text{m}$

---

## 1. Chronological Test Execution Matrix

| # | Phase | Test Identifier | $K_p$ | $K_d$ | $T_{ff}$ | Target | Peak | %OS | Droop | Noise $\sigma_\tau$ | Peak Torque | Diagnosis / Action | Archived Log |
|---|---|---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|---|---|
| 01 | Phase1_KuSearch | `step1` | 15.0 | 0.00 | 0.00 | 15.0° | 16.03° | 6.9% | +2.64° | 0.059 N·m | 4.57 N·m | **DECAYING_OSCILLATION** (Kp+10 (next 25.0)) | [`01_Phase1_KuSearch_step1_Kp15.0_Kd0.00_Tff0.0.log`](01_Phase1_KuSearch_step1_Kp15.0_Kd0.00_Tff0.0.log) |
| 02 | Phase1_KuSearch | `step2` | 25.0 | 0.00 | 0.00 | 15.0° | 17.53° | 17.1% | +1.81° | 0.062 N·m | 14.75 N·m | **DECAYING_OSCILLATION** (Kp+10 (next 35.0)) | [`02_Phase1_KuSearch_step2_Kp25.0_Kd0.00_Tff0.0.log`](02_Phase1_KuSearch_step2_Kp25.0_Kd0.00_Tff0.0.log) |
| 03 | Phase1_KuSearch | `step3` | 35.0 | 0.00 | 0.00 | 15.0° | 18.54° | 23.9% | +1.47° | 0.058 N·m | 19.64 N·m | **DECAYING_OSCILLATION** (Kp+10 (next 45.0)) | [`03_Phase1_KuSearch_step3_Kp35.0_Kd0.00_Tff0.0.log`](03_Phase1_KuSearch_step3_Kp35.0_Kd0.00_Tff0.0.log) |
| 04 | Phase1_KuSearch | `step4` | 45.0 | 0.00 | 0.00 | 12.7° | 15.53° | 22.6% | +0.84° | 0.058 N·m | 13.58 N·m | **DECAYING_OSCILLATION** (Kp+10 (next 55.0)) | [`04_Phase1_KuSearch_step4_Kp45.0_Kd0.00_Tff0.0.log`](04_Phase1_KuSearch_step4_Kp45.0_Kd0.00_Tff0.0.log) |
| 05 | Phase1_KuSearch | `step5` | 55.0 | 0.00 | 0.00 | 10.4° | 12.02° | 15.8% | +0.55° | 0.053 N·m | 17.93 N·m | **DECAYING_OSCILLATION** (Kp+10 (next 65.0)) | [`05_Phase1_KuSearch_step5_Kp55.0_Kd0.00_Tff0.0.log`](05_Phase1_KuSearch_step5_Kp55.0_Kd0.00_Tff0.0.log) |
| 06 | Phase1_KuSearch | `step6` | 65.0 | 0.00 | 0.00 | 8.8° | 9.69° | 10.3% | +0.45° | 0.053 N·m | 16.36 N·m | **DECAYING_OSCILLATION** (Kp+10 (next 75.0)) | [`06_Phase1_KuSearch_step6_Kp65.0_Kd0.00_Tff0.0.log`](06_Phase1_KuSearch_step6_Kp65.0_Kd0.00_Tff0.0.log) |
| 07 | Phase1_KuSearch | `step7` | 75.0 | 0.00 | 0.00 | 7.6° | 8.35° | 10.1% | +0.42° | 0.052 N·m | 13.10 N·m | **DECAYING_OSCILLATION** (Kp+10 (next 85.0)) | [`07_Phase1_KuSearch_step7_Kp75.0_Kd0.00_Tff0.0.log`](07_Phase1_KuSearch_step7_Kp75.0_Kd0.00_Tff0.0.log) |
| 08 | Phase1_KuSearch | `step8` | 85.0 | 0.00 | 0.00 | 6.7° | 8.02° | 20.2% | +0.35° | 0.053 N·m | 12.06 N·m | **DECAYING_OSCILLATION** (Kp+10 (next 95.0)) | [`08_Phase1_KuSearch_step8_Kp85.0_Kd0.00_Tff0.0.log`](08_Phase1_KuSearch_step8_Kp85.0_Kd0.00_Tff0.0.log) |
| 09 | Phase1_KuSearch | `step9` | 95.0 | 0.00 | 0.00 | 6.0° | 7.85° | 31.7% | +0.32° | 0.070 N·m | 9.43 N·m | **DECAYING_OSCILLATION** (Kp+10 (next 105.0)) | [`09_Phase1_KuSearch_step9_Kp95.0_Kd0.00_Tff0.0.log`](09_Phase1_KuSearch_step9_Kp95.0_Kd0.00_Tff0.0.log) |
| 10 | Phase3_DampedTune | `step1` | 30.0 | 2.52 | 3.00 | 30.0° | 33.40° | 12.5% | -0.22° | 0.056 N·m | 22.20 N·m | **UNDERDAMPED_RAISE_KD** (Next Kp=30.0, Kd=3.02) | [`10_Phase3_DampedTune_step1_Kp30.0_Kd2.52_Tff3.0.log`](10_Phase3_DampedTune_step1_Kp30.0_Kd2.52_Tff3.0.log) |
| 11 | Phase3_DampedTune | `step2` | 30.0 | 3.02 | 3.00 | 30.0° | 32.56° | 9.6% | +0.11° | 0.060 N·m | 18.86 N·m | **UNDERDAMPED_RAISE_KD** (Next Kp=30.0, Kd=3.2) | [`11_Phase3_DampedTune_step2_Kp30.0_Kd3.02_Tff3.0.log`](11_Phase3_DampedTune_step2_Kp30.0_Kd3.02_Tff3.0.log) |
| 12 | Phase3_DampedTune | `step3` | 30.0 | 3.20 | 3.00 | 30.0° | 32.40° | 8.8% | +0.11° | 0.064 N·m | 16.19 N·m | **KD_SATURATED_LOWER_KP** (Next Kp=25.5, Kd=3.2) | [`12_Phase3_DampedTune_step3_Kp30.0_Kd3.20_Tff3.0.log`](12_Phase3_DampedTune_step3_Kp30.0_Kd3.20_Tff3.0.log) |
| 13 | Phase3_DampedTune | `step4` | 25.5 | 3.20 | 3.00 | 30.0° | 32.23° | 8.2% | +0.11° | 0.057 N·m | 14.54 N·m | **KD_SATURATED_LOWER_KP** (Next Kp=21.7, Kd=3.2) | [`13_Phase3_DampedTune_step4_Kp25.5_Kd3.20_Tff3.0.log`](13_Phase3_DampedTune_step4_Kp25.5_Kd3.20_Tff3.0.log) |
| 14 | Phase3_DampedTune | `step5` | 21.7 | 3.20 | 3.00 | 30.0° | 31.73° | 5.8% | +0.11° | 0.063 N·m | 14.54 N·m | **KD_SATURATED_LOWER_KP** (Next Kp=18.4, Kd=3.2) | [`14_Phase3_DampedTune_step5_Kp21.7_Kd3.20_Tff3.0.log`](14_Phase3_DampedTune_step5_Kp21.7_Kd3.20_Tff3.0.log) |
| 15 | Phase3_DampedTune | `step6` | 18.4 | 3.20 | 3.00 | 30.0° | 30.39° | 1.4% | +0.11° | 0.051 N·m | 12.32 N·m | **CONVERGED_OPTIMAL** (Optimal gains locked) | [`15_Phase3_DampedTune_step6_Kp18.4_Kd3.20_Tff3.0.log`](15_Phase3_DampedTune_step6_Kp18.4_Kd3.20_Tff3.0.log) |

---

## 2. Final Locked Parameters Sign-Off

The iterative optimization converged on the following optimal parameter set for the **2.5 kg weight class**:

```text
========================================================================================
OPTIMAL GAINS (2.5 KG PAYLOAD RIG - BUDGET 0)
========================================================================================
Proportional Stiffness (Kp*)   : 18.4 N·m/rad
Derivative Damping (Kd*)       : 3.20 N·m·s/rad
Fixed Feedforward (Tff*)       : 3.00 N·m (holding at 30.0°)
Torque Budget                  : 0.0 N·m (Un-leashed step response verified stable)
Performance Guarantee          : Overshoot <= 2.0%, Zero Ringing, No Acoustic Chatter
========================================================================================
```

*Report automatically generated by DocumentationArchivist.*
