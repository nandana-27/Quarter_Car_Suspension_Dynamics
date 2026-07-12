# 3D Vehicle Active Suspension Dynamics

> 🛠️ [Click Here to view and interact with the live 3D CAD model in Onshape](https://cad.onshape.com/documents/2111940ad154448895b5daec/w/d78e4364ca897b6093b7f3a2/e/09ddf0f4650f438e25e52960)

## Overview
This project simulates the vertical dynamics of a quarter-car suspension system. The physical plant was modeled in 3D CAD and imported into a virtual physics environment to establish baseline passive performance metrics (ride comfort and suspension deflection) in preparation for active control system design.

## 1. The Physical Plant 
![3D Suspension Animation](suspension_v2.gif)

To ensure dynamic accuracy, the physical plant was calibrated by:
* Assigning accurate mass properties to the sprung (chassis) and unsprung (wheel) masses.
* Resolving spatial joint constraints to restrict motion to the vertical axis.
* Simulating synthesized road disturbances (step inputs/bumps) to excite the system.

## 2. Baseline Passive Performance
![Baseline Passive Performance](baseline_results.png)

To establish a baseline, the passive suspension was tested against a standard road disturbance. The key metrics tracked were:
* **Ride Comfort:** Measured via the sprung mass acceleration.
* **Safety (Suspension Travel):** Measured via the maximum suspension deflection to ensure the mechanical strut does not bottom out.
* **Tyre Handling (Road Grip):** Measured via tyre deflection to ensure the rubber maintains constant contact with the road surface without excessive bouncing.

## 3. System Architecture
![Simulink Architecture](suspension_v2.png)

## 4. Project Roadmap (Upcoming Work)
The physical plant is now fully constrained and validated. The next phases of this project include:
- [ ] Deriving the mathematical State-Space (A, B, C, D) matrices for the system.
- [ ] Designing and tuning a digital PID controller to minimize chassis acceleration.
- [ ] Implementing an LQR controller to optimize the trade-off between ride comfort and tire handling.
