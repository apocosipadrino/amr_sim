# Controller & Firmware Tuning Guide (`config/`)

All control gains, switching thresholds, and simulated firmware brake parameters can be modified without recompiling the Go binary.

## Structure of `modes.yaml`

### 1. `firmware_brake` (Motor Driver / Firmware Emulation)
* **`engage_vel_threshold` (`m/s`):** Linear velocity threshold below which the firmware considers the robot stationary.
* **`engage_delay_ms` (`ms`):** Dead-time delay before engaging the mechanical holding brake.
* **`release_torque_hysteresis` (`Nm`):** Extra torque margin required above the static gravitational holding torque ($m \cdot g \cdot \sin(\theta) \cdot r$) to disengage the brake. Models static friction and electromechanical release delay.

### 2. `mode_switching` (Context Selector)
* **`pitch_enter_ramp_deg`:** IMU pitch threshold to switch from `FLAT_PID` to `RAMP_ROBUST`.
* **`pitch_exit_ramp_deg`:** Lower pitch threshold (angular hysteresis) to revert to `FLAT_PID` when leveling off, preventing rapid mode chattering at ramp transitions.
* **`blend_time_ms`:** Linear interpolation window between PID and SMC outputs (*Bumpless Transfer*).

### 3. `controllers`
* **`flat_pid`:** Standard $K_p, K_i, K_d$ gains with a conservative torque limit (`80 Nm`) optimized for smooth, energy-efficient tracking on level floors.
* **`ramp_robust_smc`:**
  * `lambda`: Sliding surface slope ($s = \dot{e} + \lambda e$). Higher values speed up convergence at the cost of higher peak torque demand.
  * `k_gain`: Robust switching gain that rejects friction disturbances (*slip*) and Center of Mass shifts caused by payload elevation.
  * `boundary_layer`: Thickness ($\phi$) of the $\tanh(s / \phi)$ saturation function. Smooths control action to prevent high-frequency actuator *chattering*.
  * `gravity_ff_gain`: Multiplier applied to the analytical gravity feedforward term based on total mass and incline angle.
