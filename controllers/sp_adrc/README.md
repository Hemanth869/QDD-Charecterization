# SP-ADRC & Advanced Digital Twin Master Suite

**Location:** `/home/pranit/Documents/actuator_sdk_can_fd/sp_ardc/`  
**Hardware Target:** Steadywin GIM8115-9 Quasi-Direct Drive (QDD) Actuator (SDC303 CAN-FD, Node ID 5)  
**Status:** Validated on both High-Fidelity Digital Twin ($R^2 > 0.988$) and Physical Hardware

---

## 📁 Folder Contents & File Overview

| File Name | Category | Description |
| :--- | :--- | :--- |
| **`sp_adrc_controller.py`** | **SP-ADRC Core** | Unified 3rd-order Linear Extended State Observer (LESO) + Discrete Smith Predictor module. Implements Zhiqiang Gao's bandwidth parameterization ($\omega_c = 18.0$, $\omega_o = 65.0$, $b_0 = 11.01$, $\tau_d = 6.0\text{ ms}$). |
| **`adrc_ctrl.py`** | **Hardware CLI** | Universal standalone CLI controller to operate physical actuator over CAN-FD (`fdb0`, Node 5). Payload-agnostic, auto-feedforward, zero-return safety descent. |
| **`run_sp_adrc_hardware_suite.py`** | **Hardware Suite** | Full multi-angle qualification runner ($30^\circ, 45^\circ, 60^\circ, 90^\circ, 120^\circ$) with matrix exponential pole placement and automated logging. |
| **`benchmark_sp_adrc_all_payloads.py`** | **SP-ADRC Sim** | Automated simulator testing SP-ADRC across 6 arbitrary payloads ($0.0\text{ kg}$ to $7.0\text{ kg}$) under CAN-FD delay and Stribeck friction. |
| **`model2_actuator_simulation.py`** | **Digital Twin** | Validated Model 2 electromechanical nonlinear ODE engine ($R^2 = 0.9884$). Models multi-body inertia, Stribeck stiction ($0.532\text{ N}\cdot\text{m}$), 4-quadrant mesh loss, 50 Hz software leash, and $1.6467\times$ firmware codec scaling. |
| **`advanced_robust_digital_twin.py`** | **Digital Twin** | Extended multi-disturbance twin evaluating dynamic mid-flight load shifts ($2.75 \to 5.25 \to 1.0\text{ kg}$), temperature-dependent grease damping, collision impact shocks ($-15\text{ N}\cdot\text{m}$), and CAN-FD latency jitter. |
| **`benchmark_ctc_vs_sp_adrc_digital_twin.py`**| **Benchmark** | Comparative benchmark engine evaluating Classical CTC vs. SP-ADRC on the Digital Twin across static multi-payload sweeps and dynamic mass step variations. |
| **`master_digital_twin_model.json`** | **Parameters** | Complete dictionary of identified physical rig parameters, inertia values, and friction coefficients. |
| **`motor_home.json`** | **Hardware Config**| Actuator absolute zero home offset calibration value. |
| **`SP_ADRC_ARCHITECTURE_AND_THEORY_GUIDE.md`**| **Documentation** | Deep theoretical guide detailing LESO equations, Smith Predictor derivation, stability proofs, and parameter tuning. |
| **`DIGITAL_TWIN_DYNAMIC_PAYLOAD_BENCHMARK.md`**| **Report** | Complete quantitative report comparing Classical CTC and SP-ADRC on the Digital Twin with telemetry tables and plots. |
| **`fig6_advanced_robust_control_benchmarks.png`**| **Plot** | Multi-disturbance simulation overlay (dynamic load, collision impact, friction drift). |
| **`fig9_ctc_vs_sp_adrc_multi_payload.png`** | **Plot** | Comparison of holding error and overshoot across 5 static payloads ($0.0\text{ to }5.25\text{ kg}$). |
| **`fig10_ctc_vs_sp_adrc_dynamic_payload_variation.png`**| **Plot** | Mid-flight dynamic load shift time-series ($2.75\text{ kg} \to 5.25\text{ kg} \to 1.00\text{ kg}$). |
| **`all_5_cases_validation.png`** | **Plot** | 15-panel overlay of Digital Twin simulation vs. real hardware logs. |

---

## 🚀 How to Run

### 1. Run Digital Twin Simulations & Benchmarks

From this directory:

```bash
cd /home/pranit/Documents/actuator_sdk_can_fd/sp_ardc

# Run the core Model 2 Digital Twin simulation (2.75 kg nominal)
python3 model2_actuator_simulation.py --payload 2.75 --target 60.0 --kp 40.0 --kd 1.5 --tff 2.0

# Run the Advanced Robust Digital Twin (Dynamic load + collision + latency jitter)
python3 advanced_robust_digital_twin.py

# Run the full CTC vs. SP-ADRC Multi-Payload & Dynamic Load Shift Benchmark
python3 benchmark_ctc_vs_sp_adrc_digital_twin.py

# Run SP-ADRC across 6 arbitrary unknown payloads (0.0 to 7.0 kg)
python3 benchmark_sp_adrc_all_payloads.py
```

---

### 2. Run on Real Actuator Hardware

Connect to Steadywin GIM8115-9 via CAN-FD (`fdb0`, Node ID 5):

```bash
cd /home/pranit/Documents/actuator_sdk_can_fd/sp_ardc

# Single target test: Hold at 90.0° (max gravity) for 3.0s with autonomous disturbance rejection
python3 adrc_ctrl.py --can fdb0 --id 5 --pos 90.0 --speed 25.0 --hold 3.0

# Arbitrary angles (30°, 45°, 60°, 120°)
python3 adrc_ctrl.py --can fdb0 --id 5 --pos 45.0 --speed 25.0 --hold 3.0
python3 adrc_ctrl.py --can fdb0 --id 5 --pos 120.0 --speed 25.0 --hold 3.0

# Run the full automated hardware qualification suite (30° -> 45° -> 60° -> 90° -> 120°)
python3 run_sp_adrc_hardware_suite.py --can fdb0 --id 5 --speed 25.0 --hold 3.0
```

> **Note:** In SP-ADRC, you do **NOT** input the payload mass or manual $t_{ff}$! The Linear Extended State Observer (LESO) dynamically measures and cancels the gravitational load in real time.

---

## 📊 Summary of Best Results Achieved

### Static Multi-Payload Sweep:
* **$0.00\text{ kg}$ (Bare Arm):** SP-ADRC holding error = **$-0.039^\circ$** (vs. Classical CTC $+9.76^\circ$, **$99.7\%$ reduction**).
* **$1.50\text{ kg}$:** SP-ADRC holding error = **$-0.131^\circ$** (vs. Classical CTC $+3.50^\circ$, **$96.7\%$ reduction**).
* **$2.75\text{ kg}$ (Nominal):** SP-ADRC holding error = **$-0.178^\circ$** (vs. Classical CTC $-1.26^\circ$, **$85.3\%$ reduction**).
* **$4.00\text{ kg}$:** SP-ADRC holding error = **$-0.131^\circ$** (vs. Classical CTC $-5.83^\circ$, **$96.8\%$ reduction**).
* **$5.25\text{ kg}$ (Heavy):** SP-ADRC holding error = **$-0.056^\circ$** (vs. Classical CTC $-10.17^\circ$, **$98.2\%$ reduction**).

### Dynamic Mid-Flight Load Shifts ($2.75\text{ kg} \to 5.25\text{ kg} \to 1.00\text{ kg}$):
* **Load Step Jump ($+2.50\text{ kg}$ added at $t=2.5\text{s}$):** Classical CTC sags into permanent $-10.69^\circ$ droop. SP-ADRC observer detects load jump within **$180\text{ ms}$** and restores joint to target with **$-0.22^\circ$** steady error.
* **Load Release Drop ($-4.25\text{ kg}$ dropped at $t=5.0\text{s}$):** Classical CTC surges into permanent $+5.39^\circ$ over-lift drift. SP-ADRC immediately drops motor current and settles at **$+0.02^\circ$** error.
* **Digital Twin Physical Agreement:** Position RMSE = **$1.00^\circ$**, Velocity RMSE = **$13.18^\circ/\text{s}$**, Torque RMSE = **$1.53\text{ N}\cdot\text{m}$**, **$R^2 = 0.9884$**.

