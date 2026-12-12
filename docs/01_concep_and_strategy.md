# 01. Concept, Control Strategy & Validation Methodology

## 1. Problem Statement
Autonomous Mobile Robots (AMRs) equipped with vertical lift mechanisms operate across heterogeneous environments—transitioning from flat warehouse floors to steep loading ramps while carrying payloads ranging from `50 kg` to `300 kg`.

A single static controller faces an inherent trade-off:
* **Classical PID Controllers** perform reliably on level ground with minimal computational overhead and low energy consumption. However, on inclines with elevated payloads, standard PID loops struggle with unmodeled gravitational pull, shifting Center of Mass (CoM), longitudinal wheel *slip*, and actuator dead-times caused by firmware-locked holding brakes.
* **Robust Controllers (e.g., Sliding Mode Control - SMC)** reject external disturbances and parameter uncertainties effectively on slopes, but introduce unnecessary control effort, higher power consumption, and potential high-frequency torque *chattering* when operating on benign, flat surfaces.

---

## 2. Core Hypothesis
> **A context-aware hybrid control architecture (Gain Scheduling with Bumpless Transfer) outperforms single-controller setups across mixed-terrain duty cycles.**

Specifically:
1. **Flat Ground (`|pitch| < θ_enter`):** A tuned **PID controller** minimizes energy consumption (`Wh/kg`) and mechanical wear.
2. **Inclines & High-Load Regimes (`|pitch| ≥ θ_enter`):** A **Sliding Mode Controller (SMC) augmented with analytical gravity feedforward** prevents *rollback* during uphill starts, suppresses wheel *slip* on low-friction patches, and compensates for CoM elevation shifts.
3. **Transition Zones (Break-over):** Linear output interpolation (*Bumpless Transfer*) combined with angular hysteresis prevents torque discontinuities when entering or exiting ramps.

---

## 3. Physical & Firmware Edge Cases Modeled
To ensure simulation results translate reliably to physical hardware, the environment explicitly models four non-idealities often omitted in kinematic simulations:

### A. Dynamic Center of Mass (Variable Lift Height)
Raising the payload platform (`lift_z ∈ [0.0, 0.60] m`) alters the robot's total inertia tensor and shifts the CoM upward. On an incline of angle $\theta$, this increases load transfer toward the downhill axle, reducing normal force ($N$) and maximum available traction force ($F_{max} = \mu \cdot N$) on the uphill contact patch.

### B. Firmware Holding Brake & Release Hysteresis
Real-world motor drivers lock mechanical or phase brakes when stationary to conserve battery and prevent drift.
* **Engagement (`LOCKED`):** Triggered when true linear velocity stays below `v_threshold` (`0.015 m/s`) for `t_delay` (`150 ms`) under zero velocity command.
* **Release Hysteresis (`UNLOCKING`):** When a new motion command arrives on a slope, the brake remains mechanically engaged until the requested motor torque exceeds the static gravitational holding torque plus a hysteresis margin:
  $$\tau_{cmd} > \left( m_{total} \cdot g \cdot \sin(\theta) \cdot r_{wheel} \right) + \tau_{hysteresis}$$
  *Failure to build this torque rapidly results in momentary rollback once the brake releases.*

### C. Longitudinal Wheel Slip
A low-friction patch ($\mu = 0.22$) is injected mid-ramp to simulate wet concrete, dust, or oil. During slip events, wheel encoder velocity ($v_{wheel}$) diverges from true chassis velocity ($v_{true}$), testing whether the controller saturates or recovers traction smoothly.

### D. Control Loop & Telemetry Decoupling
Physics steps at `1000 Hz` (`1 ms`), while the Go control engine executes asynchronously over UDP at `200 Hz` (`5 ms`), mirroring real-world CAN bus / ROS 2 control loop latencies.

---

## 4. Experimental Strategy & Benchmarking Matrix
To determine the optimal operating mode per environment, every physical scenario is evaluated against three controller profiles:

| Profile ID | Flat Ground Strategy | Ramp Strategy | Purpose |
| :--- | :--- | :--- | :--- |
| **`PID_ONLY`** | PID | PID | Establishes baseline limitations (rollback, slip recovery). |
| **`SMC_ONLY`** | SMC + Gravity FF | SMC + Gravity FF | Establishes peak robustness and energy cost upper bound. |
| **`HYBRID`** | PID | SMC + Gravity FF | Evaluates context switching, bumpless transfer, and overall efficiency. |

### Key Performance Indicators (KPIs)
Controllers are scored using four quantitative metrics extracted from `logs/sim_metrics.csv`:
1. **Tracking Accuracy (`RMSE`):** Root Mean Square Error between `v_cmd_ref` and `v_true` (`m/s`).
2. **Uphill Start Rollback (`Δx_rollback`):** Maximum backward displacement (`mm`) after brake release at `t = 9.0s`.
3. **Traction Control (`Peak Slip Ratio`):** Maximum longitudinal slip $\frac{v_{wheel} - v_{true}}{\max(|v_{wheel}|, |v_{true}|)}$ when crossing the low-friction zone.
4. **Energy Efficiency (`Total Energy`):** Mechanical energy consumed ($\int |\tau \cdot \omega| \, dt$ in `Wh`) segmented by flat vs. ramp phases.

---

## 5. Roadmap for Future Iterations
* **Phase 1 (Current):** Open-loop context switching via IMU pitch angle (`modes.yaml`).
* **Phase 2:** Online mass and slope estimation using Recursive Least Squares (RLS) to eliminate reliance on known `PAYLOAD_MASS_KG`.
* **Phase 3:** Lateral slope (*cross-slope*) disturbances and asymmetric wheel friction testing.
