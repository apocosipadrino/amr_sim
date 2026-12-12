# AMR Ramp & Payload Control Simulator (`amr-ramp-control-sim`)

A lightweight, reproducible, headless simulation environment built with **Docker**, **MuJoCo**, and **Go** to benchmark and validate control strategies for Autonomous Mobile Robots (AMRs) operating on ramps with variable-height payloads, low-friction surfaces (*slip*), and firmware-locked mechanical brakes with hysteresis.

## Project Objective
Experimentally validate the performance of a **context-aware hybrid control architecture (*Gain Scheduling* / *Bumpless Transfer*)**:
* **Flat Terrain (Straightaways):** Classic **PID Controller** (low power consumption, smooth trajectory tracking, zero *chattering*).
* **Inclines / Heavy Loads (Ramps):** **Robust Sliding Mode Controller (SMC) + Gravity Compensation** (handles payload mass variations, shifting Center of Mass height, traction loss, and brake release dead-times).

---

## System Architecture

```text
┌─────────────────────────────┐         UDP (200 Hz)         ┌─────────────────────────────┐
│        sim-core (Python)    │ ─────── Telemetry ─────────► │      ctrl-engine (Go)       │
│  • MuJoCo Physics (1000 Hz) │   (IMU, v_wheel, lift_z)     │  • Mode Selector (IMU)      │
│  • Procedural Ramp & Slip   │                              │  • Bumpless Transfer          │
│  • Firmware Brake Hysteresis│ ◄────── Torques (Nm) ─────── │  • PID (Flat) / SMC (Ramp)  │
└─────────────────────────────┘                              └─────────────────────────────┘
               │
               ▼
      logs/sim_metrics.csv
```

* **`sim-core` (Python + MuJoCo):** Runs multi-body dynamics at 1 kHz without GPU dependencies. Dynamically configures ramp angle, payload mass, prismatic lift height, and a mid-ramp low-friction patch at startup. Emulates firmware brake locking (`LOCKED` / `UNLOCKING` with torque hysteresis).
* **`ctrl-engine` (Go):** Concurrent, deterministic control node that loads rules from `config/modes.yaml`, manages mode switching with angular hysteresis, and executes smooth output blending (*bumpless transfer*) to prevent torque spikes.

---

## Baseline Physical Parameters

| Parameter | Default Value | Configurable Range |
| :--- | :--- | :--- |
| Chassis + wheels mass | `128.0 kg` | Fixed in MJCF |
| Payload mass | `200.0 kg` | `50.0 – 300.0 kg` |
| Lift elevation (`lift_z`) | `0.45 m` | `0.00 – 0.60 m` |
| Drive wheel radius | `0.10 m` | `0.10 m` |
| Ramp angle | `12.0°` (~21% grade) | `0.0° – 20.0°` |
| Floor / *slip* patch friction | `0.65` / `0.22` | `0.15 – 0.85` |
| Brake release hysteresis | `+18.0 Nm` | Configurable in YAML |

---

## Quick Start

### Prerequisites
* Docker & Docker Compose v2+

### 1. Run the Default Scenario (Hybrid Mode)
```bash
docker compose up --build
```
Once the 14-second simulation completes, full telemetry and control metrics are saved to `logs/sim_metrics.csv`.

### 2. Run Extreme Scenarios (Environment Variables)
Modify physical test conditions on the fly without rebuilding images:
```bash
RAMP_ANGLE_DEG=15.0 \
PAYLOAD_MASS_KG=280.0 \
LIFT_HEIGHT_M=0.60 \
SLIP_PATCH_FRICTION=0.18 \
docker compose up
```

---

## Built-in Test Profile
Every simulation run automatically executes the following validation sequence:
1. **`t = 0.0s – 2.5s` (Flat Ground):** Accelerates to `0.8 m/s` on level floor (`FLAT_PID`).
2. **`t = 2.5s – 6.0s` (Ramp Entry + Slip):** Transitions onto the incline, switches to `RAMP_ROBUST`, and crosses a low-friction patch (`μ = 0.22`).
3. **`t = 6.0s – 9.0s` (Mid-Ramp Hold):** Velocity reference drops to `0.0 m/s`. The robot halts and engages the **firmware brake lock** after 150 ms.
4. **`t = 9.0s – 14.0s` (Uphill Restart):** Velocity reference returns to `0.8 m/s`. Evaluates the controller's ability to overcome brake release hysteresis (`+18 Nm`) without *rollback*.

---

## A/B Controller Benchmarking
Compare how each control strategy performs across different environments by swapping `config/modes.yaml` or adjusting the switching threshold:
* **Hybrid (Recommended):** Default `config/modes.yaml` (PID on flat ground, SMC on ramps).
* **PID Only:** Set `pitch_enter_ramp_deg: 90.0` (demonstrates *rollback* upon brake release on inclines and wheel spin on the low-friction patch).
* **Robust Only (SMC):** Set `pitch_enter_ramp_deg: 0.0` (demonstrates higher energy draw and unnecessary torque activity on flat ground).
# AMR Ramp & Payload Control Simulator (`amr-ramp-control-sim`)

A lightweight, reproducible, headless simulation environment built with **Docker**, **MuJoCo**, and **Go** to benchmark and validate control strategies for Autonomous Mobile Robots (AMRs) operating on ramps with variable-height payloads, low-friction surfaces (*slip*), and firmware-locked mechanical brakes with hysteresis.

## Project Objective
Experimentally validate the performance of a **context-aware hybrid control architecture (*Gain Scheduling* / *Bumpless Transfer*)**:
* **Flat Terrain (Straightaways):** Classic **PID Controller** (low power consumption, smooth trajectory tracking, zero *chattering*).
* **Inclines / Heavy Loads (Ramps):** **Robust Sliding Mode Controller (SMC) + Gravity Compensation** (handles payload mass variations, shifting Center of Mass height, traction loss, and brake release dead-times).

---

## System Architecture

```text
┌─────────────────────────────┐         UDP (200 Hz)         ┌─────────────────────────────┐
│        sim-core (Python)    │ ─────── Telemetry ─────────► │      ctrl-engine (Go)       │
│  • MuJoCo Physics (1000 Hz) │   (IMU, v_wheel, lift_z)     │  • Mode Selector (IMU)      │
│  • Procedural Ramp & Slip   │                              │  • Bumpless Transfer          │
│  • Firmware Brake Hysteresis│ ◄────── Torques (Nm) ─────── │  • PID (Flat) / SMC (Ramp)  │
└─────────────────────────────┘                              └─────────────────────────────┘
               │
               ▼
      logs/sim_metrics.csv
```

* **`sim-core` (Python + MuJoCo):** Runs multi-body dynamics at 1 kHz without GPU dependencies. Dynamically configures ramp angle, payload mass, prismatic lift height, and a mid-ramp low-friction patch at startup. Emulates firmware brake locking (`LOCKED` / `UNLOCKING` with torque hysteresis).
* **`ctrl-engine` (Go):** Concurrent, deterministic control node that loads rules from `config/modes.yaml`, manages mode switching with angular hysteresis, and executes smooth output blending (*bumpless transfer*) to prevent torque spikes.

---

## Baseline Physical Parameters

| Parameter | Default Value | Configurable Range |
| :--- | :--- | :--- |
| Chassis + wheels mass | `128.0 kg` | Fixed in MJCF |
| Payload mass | `200.0 kg` | `50.0 – 300.0 kg` |
| Lift elevation (`lift_z`) | `0.45 m` | `0.00 – 0.60 m` |
| Drive wheel radius | `0.10 m` | `0.10 m` |
| Ramp angle | `12.0°` (~21% grade) | `0.0° – 20.0°` |
| Floor / *slip* patch friction | `0.65` / `0.22` | `0.15 – 0.85` |
| Brake release hysteresis | `+18.0 Nm` | Configurable in YAML |

---

## Quick Start

### Prerequisites
* Docker & Docker Compose v2+

### 1. Run the Default Scenario (Hybrid Mode)
```bash
docker compose up --build
```
Once the 14-second simulation completes, full telemetry and control metrics are saved to `logs/sim_metrics.csv`.

### 2. Run Extreme Scenarios (Environment Variables)
Modify physical test conditions on the fly without rebuilding images:
```bash
RAMP_ANGLE_DEG=15.0 \
PAYLOAD_MASS_KG=280.0 \
LIFT_HEIGHT_M=0.60 \
SLIP_PATCH_FRICTION=0.18 \
docker compose up
```

---

## Built-in Test Profile
Every simulation run automatically executes the following validation sequence:
1. **`t = 0.0s – 2.5s` (Flat Ground):** Accelerates to `0.8 m/s` on level floor (`FLAT_PID`).
2. **`t = 2.5s – 6.0s` (Ramp Entry + Slip):** Transitions onto the incline, switches to `RAMP_ROBUST`, and crosses a low-friction patch (`μ = 0.22`).
3. **`t = 6.0s – 9.0s` (Mid-Ramp Hold):** Velocity reference drops to `0.0 m/s`. The robot halts and engages the **firmware brake lock** after 150 ms.
4. **`t = 9.0s – 14.0s` (Uphill Restart):** Velocity reference returns to `0.8 m/s`. Evaluates the controller's ability to overcome brake release hysteresis (`+18 Nm`) without *rollback*.

---

## A/B Controller Benchmarking
Compare how each control strategy performs across different environments by swapping `config/modes.yaml` or adjusting the switching threshold:
* **Hybrid (Recommended):** Default `config/modes.yaml` (PID on flat ground, SMC on ramps).
* **PID Only:** Set `pitch_enter_ramp_deg: 90.0` (demonstrates *rollback* upon brake release on inclines and wheel spin on the low-friction patch).
* **Robust Only (SMC):** Set `pitch_enter_ramp_deg: 0.0` (demonstrates higher energy draw and unnecessary torque activity on flat ground).
