# 3D Vehicle Active Suspension Dynamics

> 🛠️ [Click Here to view and interact with the live 3D CAD model in Onshape](https://cad.onshape.com/documents/2111940ad154448895b5daec/w/d78e4364ca897b6093b7f3a2/e/09ddf0f4650f438e25e52960)

## Overview
This project simulates the vertical dynamics of a quarter-car suspension system. The physical plant was modeled in 3D CAD and imported into a virtual physics environment to establish baseline passive performance metrics (ride comfort and suspension deflection) in preparation for active control system design. An active PID controller has since been added and benchmarked against the passive baseline using tyre deflection as the performance signal. Lower tyre deflection means more grip, which means better vehicle handling.

## 1. The Physical Plant 
![3D Suspension Animation](suspension_v2.gif)

To ensure dynamic accuracy, the physical plant was calibrated by:
- Assigning accurate mass properties to the sprung (chassis) and unsprung (wheel) masses.
- Resolving spatial joint constraints to restrict motion to the vertical axis.
- Simulating synthesized road disturbances (step inputs/bumps) to excite the system.

## 2. Baseline Passive Performance
![Baseline Passive Performance](baseline_results.png)

To establish a baseline, the passive suspension was tested against a standard road disturbance. The key metrics tracked were:
- **Ride Comfort:** Measured via the sprung mass acceleration.
- **Safety (Suspension Travel):** Measured via the maximum suspension deflection to ensure the mechanical strut does not bottom out.
- **Tyre Deflection (Road Grip):** Measured via tyre deflection to ensure the rubber maintains constant contact with the road surface without excessive bouncing. Lower tyre deflection means more grip, and more grip means better vehicle handling.

## 3. System Architecture
![Simulink Architecture](suspension_v2.png)

**Updated architecture with the active PID controller (v3):**

![Simulink Architecture with PID Controller](suspension_v3_tire.png)

The v3 model adds a PID controller (proportional, integral and derivative paths, with gains of 30, 1 and 110 respectively) that feeds an actuator force (`fa`) into the suspension. Scopes log the spring-damper signals, suspension deflection (safety), suspension acceleration (ride height), tyre deflection and chassis heave (stability).

## 4. Active PID Control Results
A closed-loop PID controller was added to the plant and compared against the passive baseline. Both runs used the same road disturbance: a **step input applied at t = 1.0 s** (step height of 0.01). The signal evaluated is **tyre deflection**, with a steady-state value of ≈ 0.2516.

> **Note on the first second (t < 1.0 s):** The tyre deflection and oscillations seen before the step are not caused by the road disturbance. They come from the model dropping onto the ground and settling under its own weight at the start of the simulation. This initial transient is excluded from the analysis, so only the step response (t ≥ 1.0 s) is evaluated.

### Tyre Deflection: Passive vs Active PID

The plots below overlay the passive run (red) and the PID run (blue). The PID response has visibly smaller peaks after the step and decays faster.

**Full simulation (0 to 9 s):**

![Tyre Deflection Comparison, Full Run](suspension_v3_comparison.png)

**Zoomed on the step response (from t = 0.8 s):**

![Tyre Deflection Comparison, Step Response](suspension_v3_comparison_t1.png)

### Scope Measurements (Cursor Peaks)

Peak values were read from the Simulink scope using the peak finder. The blue trace in each plot is the step input (applied at t = 1.0 s).

**Passive suspension (no PID):**

![Passive Tyre Deflection Scope](suspension_v3_npid.png)

**Active suspension (PID):**

![PID Tyre Deflection Scope](suspension_v3_pid.png)

| Metric | Passive (Non-PID) | Active (PID) | Change | Improvement |
|---|---|---|---|---|
| Settling Time (2% band) | 0.0398 s | 0.0146 s | −0.0252 s | **≈ 63.3% faster** |
| Peak Overshoot | 2.03% | 1.80% | −0.23% | **≈ 11.3% lower** |
| Peak Tyre Deflection | 0.256757 | 0.256173 | −0.000584 | Reduced peak |

**Key takeaways**
- **Faster settling:** The PID controller dissipates the bump energy much faster, bringing tyre deflection back to steady state in 14.6 ms instead of 39.8 ms.
- **Lower peak deflection:** A smaller overshoot means less variation in tyre deflection, which keeps the tyre in more consistent contact with the road.
- **Lower tyre deflection = more grip = better handling:** Because the PID-controlled suspension reduces tyre deflection, the tyre stays in firmer, steadier contact with the road. This gives more grip and therefore better vehicle handling than the passive suspension.

### How the metrics were computed
Logged data (`out.ScopeData2`) was cropped to t ≥ 1.0 s (the moment the step is applied, which also removes the initial settling of the model onto the ground), shifted so the step starts at 0 s, and passed to MATLAB's `stepinfo` with a 2% settling threshold:

```matlab
% Extract step response of tyre deflection (t >= 1.0 s)
idx    = out.tout >= 1.0;
t_step = out.tout(idx) - 1.0;
y_step = out.ScopeData2.signals(1).values(idx);

% 2% settling time, overshoot and peak
info = stepinfo(y_step, t_step, 'SettlingTimeThreshold', 0.02);

fprintf('Settling Time : %.4f s\n', info.SettlingTime);
fprintf('Overshoot     : %.2f%%\n', info.Overshoot);
fprintf('Peak          : %.6f\n',  info.Peak);
```

Each run (PID and non-PID) was saved separately (`metrics_pid.mat`, `metrics_npid.mat`) and compared with a script that calculates the percentage improvements.

## 5. Project Roadmap
The physical plant is fully constrained and validated, and the PID controller is complete. Remaining work:

- [x] Model the 3D quarter-car assembly and import it into Simscape Multibody.
- [x] Validate baseline passive suspension dynamics under step road disturbances.
- [x] Design, tune and benchmark a PID controller to reduce tyre deflection.
- [ ] Derive the mathematical State-Space (A, B, C, D) matrices for the system.
- [ ] Implement an LQR controller to optimize the trade-off between ride comfort and tyre deflection.

