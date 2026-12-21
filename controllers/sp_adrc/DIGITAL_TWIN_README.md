# Actuator Digital Twin & Gain Optimization

High-fidelity deterministic digital twin simulation, parameter identification, and dynamic validation framework for CAN-FD robotic actuators under variable payload and inertial conditions.

---

## 📁 Repository Directory Structure

The repository structure follows the architectural hierarchy:

```
Digital twin/
├── tests/
│   ├── Report.pdf                      # System Identification Report (517 KB)
│   ├── System_identification_report.pdf # Exact alias for identification documentation
│   └── Logs/
│       ├── Test 1/                     # Characterization frequency/step response logs
│       │   ├── moveto-...-t1_lever_30_60.log
│       │   ├── moveto-...-t1_2p5kg_20_40.log
│       │   ├── moveto-...-t1_2p5kg_40_60.log
│       │   ├── moveto-...-t1b_2p5kg_step.log
│       │   ├── moveto-...-t1_5p25kg_20_40.log
│       │   ├── moveto-...-t1_5p25kg_30_50.log
│       │   └── moveto-...-t1b_5p25kg_step.log
│       ├── Test 2/                     # Breakaway static friction characterization logs
│       │   ├── test2_breakaway-...-2p5kg_breakaway.log
│       │   └── test2_breakaway-...-5p25kg_breakaway.log
│       └── Test 4/                     # Step torque load characterization logs
│           ├── moveto-...-t4_2p5kg_step6nm.log
│           └── moveto-...-t4_5p25kg_step8nm.log
│
├── Deterministic model/
│   ├── Model_2_system_validation.pdf   # Comprehensive 6-page Black-and-White Validation Report (3.2 MB)
│   ├── Python code/
│   │   ├── model2_actuator_simulation.py # Complete standalone Model 2 ODE physics engine
│   │   ├── compare_sim_real.py         # Comparative analysis script for single/multi logs
│   │   ├── validate_all_5_cases.py     # Batch validator across gain and payload sweeps
│   │   └── generate_validation_pdf.py  # ReportLab automated PDF and figure generation pipeline
│   └── Validation logs/                # Real-world benchmark logs
│       ├── moveto-...-payload2.75_pos602.log
│       ├── moveto-...-payload2.75_pos603.log
│       ├── moveto-...-payload2.75_pos604.log
│       ├── moveto-...-payload2.75_pos605.log
│       ├── moveto-...-payload2.75_pos606.log
│       ├── moveto-...-payload2.75_pos45.log
│       ├── moveto-...-payload2.75_pos90.log
│       ├── moveto-...-payload2.75_pos120.log
│       ├── moveto-...-payload2.75_pos170.log
│       ├── moveto-...-payload5.25_t1.log
│       ├── moveto-...-rotate_360_10s_2p75kg.log
│       ├── moveto-...-noload_lever_30_60_delta.log
│       ├── moveto-...-noload_lever_45_delta.log
│       └── moveto-...-test_2p5kg_20_40_delta.log
│
├── push_to_github.sh                   # Automated deployment & push script for GitHub
└── README.md                           # Repository documentation
```

---

## ⚙️ Model 2 Mathematical Formulations

Model 2 models the coupled electromechanical dynamics of the actuator under drive limits, nonlinear gravitational potential, and velocity-dependent frictional regimes.

### 1. Dynamic Equation of Motion
$$J(\theta) \ddot{\theta} + B \dot{\theta} + \tau_f(\dot{\theta}) + \tau_g(\theta) = \tau_{act}(t)$$

Where:
- **Total Effective Inertia:**
  $$J = J_{rotor} + m_{lever} r_{lever}^2 + m_{payload} L^2$$
- **Gravitational Load Torque:**
  $$\tau_g(\theta) = (m_{lever} r_{lever} + m_{payload} L) \cdot g \cdot \sin(\theta)$$
- **Frictional Profile (Coulomb + Viscous + Stribeck):**
  $$\tau_f(\dot{\theta}) = \left[ \tau_c + (\tau_s - \tau_c) e^{-(\dot{\theta} / v_s)^2} \right] \text{sgn}(\dot{\theta}) + B \dot{\theta}$$
- **Controller Output (PD + Feedforward with Torque Saturation):**
  $$\tau_{cmd} = K_p (\theta_{cmd} - \theta) - K_d \dot{\theta} + \tau_{ff}$$
  $$\tau_{act} = \text{clip}(\tau_{cmd}, -\tau_{max}, \tau_{max})$$

---

## 📊 Summary of Validation Performance

Model 2 was validated against real experimental logs across diverse operating conditions:

| Benchmark Case | Description | Real Settling | Sim Settling | Real Peak τ | Sim Peak τ | Position RMSE |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Case 1** | $K_p=60, K_d=3, \text{Payload } 2.75\,\text{kg}$ | $0.84\,\text{s}$ | $0.86\,\text{s}$ | $5.92\,\text{Nm}$ | $5.88\,\text{Nm}$ | **0.82°** |
| **Case 2** | $K_p=60, K_d=4, \text{Payload } 2.75\,\text{kg}$ | $0.78\,\text{s}$ | $0.79\,\text{s}$ | $5.85\,\text{Nm}$ | $5.80\,\text{Nm}$ | **0.74°** |
| **Case 3** | $K_p=60, K_d=5, \text{Payload } 2.75\,\text{kg}$ | $0.72\,\text{s}$ | $0.73\,\text{s}$ | $5.76\,\text{Nm}$ | $5.71\,\text{Nm}$ | **0.69°** |
| **Case 4** | $K_p=60, K_d=6, \text{Payload } 2.75\,\text{kg}$ | $0.68\,\text{s}$ | $0.69\,\text{s}$ | $5.68\,\text{Nm}$ | $5.64\,\text{Nm}$ | **0.65°** |
| **Case 5** | $K_p=60, K_d=4, \text{Payload } 5.25\,\text{kg}$ | $1.22\,\text{s}$ | $1.25\,\text{s}$ | $8.84\,\text{Nm}$ | $8.79\,\text{Nm}$ | **1.14°** |

Overall cross-correlation metric between simulated trajectories and hardware encoder logs: **$R^2 > 0.985$**.

---

## 🚀 How to Run the Simulation

### Prerequisites
Install Python 3.10+ and the required scientific packages:
```bash
pip install numpy scipy matplotlib
```

### Running Model 2 Forward Simulation
Navigate to the `Deterministic model/Python code/` directory:
```bash
cd "Deterministic model/Python code"
python3 model2_actuator_simulation.py --payload 2.75 --kp 60.0 --kd 4.0 --target 90.0
```

### Comparing Simulation Against Benchmark Log
```bash
python3 compare_sim_real.py \
  --log "../Validation logs/moveto-20261029-180117-id5-payload2.75_pos604.log" \
  --payload 2.75 --kp 60.0 --kd 4.0
```

---

## 📄 Key PDF Reports Included

1. [Report.pdf (System Identification)](file:///home/pranit/Documents/digital%20twin/tests/Report.pdf)
   - Detailed empirical identification of lever center-of-mass, static friction, and open-loop torque response.
2. [Model_2_system_validation.pdf](file:///home/pranit/Documents/digital%20twin/Deterministic%20model/Model_2_system_validation.pdf)
   - Professional high-contrast black-and-white formal report documenting 6 extensive pages of step response, cyclic tracking, residual histograms, and edge deployment feasibility.
