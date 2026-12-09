# 3D Vehicle Active Suspension Dynamics (MIL / SIL)

> 🛠️ [Click Here to view and interact with the live 3D CAD model in Onshape](https://cad.onshape.com/documents/2111940ad154448895b5daec/w/d78e4364ca897b6093b7f3a2/e/09ddf0f4650f438e25e52960)

![3D Suspension Animation](suspension_v2.gif)

An **LQR state-feedback controller** paired with a **discrete Kalman observer** ($T_s = 10\text{ ms}$) was designed on a 2-DOF quarter-car model, verified on a **3-D Simscape Multibody double-wishbone suspension** over an **ISO 8608 Class C** road ($20\text{ m/s}$), and compiled into standalone ANSI C (`ert.tlc`) with `0.000e+00` MIL-vs.-SIL divergence ahead of STM32L476RG CAN HIL deployment.

> 📂 **Looking for the earlier v3 step-response PID log?** View the archived v3 step-response baseline and cursor measurements in [`docs/archive_v3_step_response.md`](docs/archive_v3_step_response.md) *(save your old README under that path in the repo)*.

---

## 1. Key Results at a Glance

All metrics are mean-removed RMS values computed over the settled steady-state window ($t > 2\text{ s}$) of a $30\text{ s}$ ISO 8608 Class C run (`Seed = 42`, $v = 20\text{ m/s}$):

* **Output-Feedback LQR + Discrete Kalman Observer ($10\text{ ms}$, 2 sensors, Locked-In Final):**
  * Using only noisy suspension deflection ($z_s - z_u$) and sprung acceleration ($\ddot{z}_s$) with $R_n = \text{diag}([(0.002)^2,\, (0.15)^2])$ and startup clamping ($\hat{x} = \mathbf{0}$ for $t < 1.0\text{ s}$), the closed-loop observer settles cleanly for $t > 2\text{ s}$: **`3.5649 m/s²` accel (`-8.5%`)**, **`9.80 mm` rattle (`-17.6%`)**, and **`5.61 mm` tire (`-3.3%`)** at only **`82.15 N` RMS force** (`331.05 N` peak, zero saturation).
  * *Sensitivity Check (`Rn(1,1) = 0.0005^2`):* Tightening deflection noise variance yields `3.5778 m/s²` accel (`-8.2%`), `9.72 mm` rattle (`-18.3%`), and `5.58 mm` tire (`-3.8%`) at `89.70 N` RMS (`354.61 N` peak).
* **Balanced Multi-Objective Full-State LQR (`Qy = [1, 0.01, 10]`):**
  * Improves every metric simultaneously: **`3.4937 m/s²` accel (`-10.3%`)**, **`9.82 mm` rattle (`-17.4%`)**, and **`5.39 mm` tire (`-7.1%`)** using **`131.61 N` RMS force** (`478.35 N` peak).
* **Equal Road-Holding Comparison (Tire RMS $\approx -20\%$):**
  * **Full-State LQR (`Qy = [1, 0.01, 50]`):** `4.3425 m/s²` accel (`+11.4%`), `10.07 mm` rattle (`-15.3%`), `4.61 mm` tire (`-20.5%`), `209.3 N` RMS force.
  * **Matched-Effort PD (`20/0/300`):** `5.0892 m/s²` accel (`+30.6%`), `11.81 mm` rattle (`-0.7%`), `4.70 mm` tire (`-19.0%`), `237.5 N` RMS force.
  * *Takeaway:* For the same ~20% road-holding gain, LQR cuts the comfort penalty nearly in thirds, reduces rattle space by 15.3% (which SISO PD cannot do), and uses less force.
* **Comfort-Weighted Full-State LQR (`Qy = [1, 0.01, 1]`):**
  * Cuts RMS body acceleration by **`36.4%`** (`2.4796 m/s²`) at a `+25.5%` tire-deflection cost (`7.28 mm`).
* **SIL Code Equivalence:**
  * Embedded Coder (`ert.tlc`) ANSI C output for `LQR_Kalman_ECU` achieved **`0.000e+00` max divergence** against Simulink MIL (requirement: $< 10^{-6}$).

---

## 2. System & Control Architecture

| Component | Specification |
| :--- | :--- |
| **Design Plant** | 2-DOF linear quarter-car: $m_s = 39.96\text{ kg}$, $m_u = 10.43\text{ kg}$, $k_s = 18{,}500\text{ N/m}$, $k_t = 70{,}000\text{ N/m}$, $b_t = 50\text{ N}\cdot\text{s/m}$, tuned effective vertical damping $b_{s,\text{eff}} = 400\text{ N}\cdot\text{s/m}$ (see Section 5.4). |
| **Evaluation Plant** | 3-D Simscape Multibody double-wishbone corner with angled coilover actuator (`±3200 N` limit). |
| **State Vector ($x$)** | $x = [z_s - z_u,\; \dot{z}_s,\; z_u - z_r,\; \dot{z}_u]^T$ (rattle space, body velocity, tire deflection, wheel velocity). |
| **Observer Sensors ($y_{\text{meas}}$)** | $2\times 1$ vector $[z_s - z_u,\; \ddot{z}_s]^T$, zero-referenced at static equilibrium (`susp0 = -0.13472 m`). |
| **Road Profile** | ISO 8608 Class C ($G_d(n_0) = 256 \times 10^{-6}\text{ m}^3$, $n_0 = 0.1\text{ cycles/m}$, $v = 20\text{ m/s}$, `Seed = 42`). |
| **Controller & Estimator** | Discrete LQR (`lqry`, $T_s = 0.01\text{ s}$, $R = 1/400^2$, $K_d = [-13616.5,\; 141.4,\; -12711.4,\; -208.4]$) + discrete steady-state Kalman filter ($R_n = \text{diag}([(0.002)^2,\, (0.15)^2])$, $G_{\text{kf}} = [B_{d,w},\, I_4]$, $\hat{x} = \mathbf{0}$ for $t < 1.0\text{ s}$). |

---

## 3. Benchmark Results (ISO 8608 Class C, $20\text{ m/s}$, $t > 2\text{ s}$)

### Primary Comparison Table

| Controller | Accel RMS ($\text{m/s}^2$) | Rattle RMS ($\text{mm}$) | Tire RMS ($\text{mm}$) | $F_{\text{rms}}$ ($\text{N}$) | $F_{\text{peak}}$ ($\text{N}$) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Passive (`0 N`)** | `3.8967` | `11.89` | `5.80` | `0.00` | `0.00` |
| **PD `20/0/300` (Ideal Cont.)** | `5.0892` (`+30.6%`) | `11.81` (`-0.7%`) | `4.70` (`-19.0%`) | `237.52` | `987.94` |
| **LQR `Qy = [1, 0.01, 1]`** | `2.4796` (`-36.4%`) | `11.20` (`-5.8%`) | `7.28` (`+25.5%`) | `188.90` | `738.20` |
| **LQR `Qy = [1, 0.01, 10]` (Full-State)** | `3.4937` (`-10.3%`) | `9.82` (`-17.4%`) | `5.39` (`-7.1%`) | `131.61` | `478.35` |
| **LQR + Kalman (`10 ms`, `Rn=[0.002, 0.15]`)** | **`3.5649` (`-8.5%`)** | **`9.80` (`-17.6%`)** | **`5.61` (`-3.3%`)** | **`82.15`** | **`331.05`** |
| **LQR + Kalman (`10 ms`, `Rn=[0.0005, 0.15]`)** | `3.5778` (`-8.2%`) | `9.72` (`-18.3%`) | `5.58` (`-3.8%`) | `89.70` | `354.61` |
| **LQR `Qy = [4, 0.01, 50]`** | `3.6123` (`-7.3%`) | `10.45` (`-12.1%`) | `5.23` (`-9.8%`) | `160.05` | `631.13` |
| **LQR `Qy = [4, 0.01, 70]`** | `3.7973` (`-2.6%`) | `10.62` (`-10.7%`) | `5.04` (`-13.1%`) | `174.63` | `695.86` |
| **LQR `Qy = [4, 0.01, 80]`** | `3.8704` (`-0.7%`) | `10.71` (`-9.9%`) | `4.97` (`-14.3%`) | `181.33` | `724.82` |
| **LQR `Qy = [4, 0.01, 100]`** | `3.9921` (`+2.4%`) | `10.89` (`-8.4%`) | `4.86` (`-16.2%`) | `193.45` | `774.08` |
| **LQR `Qy = [1, 0.01, 50]`** | `4.3425` (`+11.4%`) | `10.07` (`-15.3%`) | `4.61` (`-20.5%`) | `209.33` | `805.09` |

*Note: Both Kalman closed-loop runs use `Kd = [-13616.5, 141.4, -12711.4, -208.4]` and are evaluated over the settled steady-state window $t > 2\text{ s}$ following the $t < 1.0\text{ s}$ startup state clamp ($\hat{x} = \mathbf{0}$).*

### Additional PD Baseline Points (Same Road)

| PD Gains (`Kp / Ki / Kd`) | Accel RMS ($\text{m/s}^2$) | Rattle RMS ($\text{mm}$) | Tire RMS ($\text{mm}$) | $F_{\text{rms}}$ ($\text{N}$) | $F_{\text{peak}}$ ($\text{N}$) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`3 / 0 / 55`** | `4.0501` (`+3.9%`) | `11.88` (`-0.1%`) | `5.55` (`-4.3%`) | `46.22` | `194.49` |
| **`3 / 0 / 110`** | `4.2350` (`+8.7%`) | `11.86` (`-0.3%`) | `5.32` (`-8.3%`) | `90.97` | `379.49` |
| **`20 / 0 / 300`** | `5.0892` (`+30.6%`) | `11.81` (`-0.7%`) | `4.70` (`-19.0%`) | `237.52` | `987.94` |
| **`30 / 0 / 450`** | `5.9412` (`+52.5%`) | `11.93` (`+0.3%`) | `4.36` (`-24.8%`) | `347.40` | `1438.68` |
| **`30 / 0 / 600`** | `6.8771` (`+76.5%`) | `12.17` (`+2.4%`) | `4.11` (`-29.1%`) | `453.85` | `1909.17` |

### Performance Plots

![Steady-State RMS Comparison](docs/P1_rms_comparison.png)

![Frequency-Domain PSD & Time-Domain Comparison](docs/P1_psd_rms.png)

---

## 4. Why RMS Is Used for Evaluation

* **Captures Oscillatory Vibration Energy:** Road disturbances excite zero-mean oscillations around static equilibrium. A simple mean sits near zero and hides severe bouncing, whereas RMS squares values first so positive and negative excursions both contribute and large spikes carry higher weight.
* **Static Equilibrium Mean Removal:** Subtracting the resting offset first prevents static geometry (`+0.25164 m` tire height, `-0.13472 m` suspension rest length) from dominating the metric.
* **Statistical Stability & LQR Alignment:** Unlike single-sample peaks that vary with random white-noise seeds, RMS converges reliably over $30\text{ s}$ and directly matches the quadratic output cost minimized by LQR.

---

## 5. Engineering Log: Root Causes & Fixes

### 5.1 Road Profile Normalization & Class Mismatch
* **Problem:** Early shaping filters missed an $n_0$ factor (making the road ~10× too rough), and early state-space scripts ran Class B ($16 \times 10^{-6}\text{ m}^3$) while Multibody ran Class C ($256 \times 10^{-6}\text{ m}^3$).
* **Resolution:** Standardized gain to $2\pi n_0 \sqrt{G_d(n_0) v}$ and re-ran all state-space and Multibody baselines on Class C (`Seed = 42`, $v = 20\text{ m/s}$).

### 5.2 PID Limitations on a Coupled 4-State Plant
* **Problem:** `pidtune` step-response gains ($K_p \approx 10\text{ kN/m}$, $N = 2000\text{ rad/s}$) were unsuited for broadband disturbance rejection and exceeded the $10\text{ ms}$ Nyquist rate ($\approx 314\text{ rad/s}$). Closing a PID loop on rattle space stiffened the suspension and worsened every metric.
* **Resolution:** Switched the baseline to an ideal continuous PD loop on tire deflection ($z_u - z_r$), where $K_d$ supplies wheel damping; adding a $100\text{ rad/s}$ filter pole or $10\text{ ms}$ discretization degraded performance below passive, confirming SISO PID limits.

### 5.3 Frame Reference, Linear-Z, & Sign Corrections
* **Rattle Measurement (`Transform_Sensor1`):** Initial wiring measured chassis World heave (`12.84 mm` RMS) or horizontal wishbone scrub on the spinning wheel (`-0.091` scale, `1.12 mm` RMS). Moving `Transform_Sensor1` between `upright_1_RIGID` (Base) and `chassis_frame_1_RIGID` (Follower) along **World Z** restored true vertical $z_s - z_u$ (`11.89 mm` passive RMS, `susp0 = -0.13472 m`, verified `scale = 1.000` and `corr = 1.000` against $\int (\dot{z}_s - \dot{z}_u)\,dt$).
* **Bryson Weighting & Feedback Sign:** Fixing the `11.89 mm` rattle baseline corrected Bryson scaling (`Qy(2,2) = 0.01` verified via convergence sweep), and enforcing `-Kd` with `Matrix(K*u)` eliminated `+K*u` positive-feedback chatter.
* **Actuator Polarity:** Flat-road static tests (`+400 N` pulled chassis down `21.3 mm`; `-400 N` raised it `19.1 mm`) showed the Multibody joint force opposed $B_u$, resolved by placing `Gain = -1` between saturation and the Simulink-PS Converter.

### 5.4 3-D Linkage Damping Mismatch (`bs_eff = 400`)
* **Problem:** Full-state LQR designed with the standalone shock-absorber spec ($b_s = 1150\text{ N}\cdot\text{s/m}$) saturated at $\pm 3200\text{ N}$. Because the coilover in the 3-D double-wishbone assembly is mounted at an angle rather than vertically, the actual vertical damping resistance at the wheel is much softer than `1150 N·s/m` (whereas `ks = 18,500 N/m` already matched the 3-D static deflection of `21.3 mm` at `400 N`). Assuming `1150 N·s/m` caused LQR's velocity gains ($K_2 = -513$, $K_4 = +743$) to subtract damping that wasn't there:

| Gain-Isolation Test (`Kt`) | Accel ($\text{m/s}^2$) | Rattle ($\text{mm}$) | Tire ($\text{mm}$) | $F_{\text{rms}} / F_{\text{pk}}$ ($\text{N}$) |
| :--- | :--- | :--- | :--- | :--- |
| Damping only `[0, 300, 0, -300]` | `4.147` | `9.52` | `4.98` | `123 / 459` |
| `+` Rattle gain `[-12462, 300, 0, -300]` | `3.655` | `8.92` | `5.24` | `166 / 608` |
| `+` Tire gain `[-12462, 300, 789, -300]` | `3.659` | `8.90` | `5.25` | `168 / 615` |
| Restore design $K_2$ `[-12462, -513, 789, -300]` | `84.17` | `165.5` | `52.7` | `2386 / 3200` (sat.) |
| Restore design $K_4$ `[-12462, 300, 789, +743]` | `11.18` | `56.7` | `54.9` | `2703 / 3200` (sat.) |

* **Resolution:** Tuned the 2-DOF design model's effective vertical damping parameter to $b_{s,\text{eff}} = 400\text{ N}\cdot\text{s/m}$ to reflect the 3-D suspension's true vertical damping resistance, immediately stabilizing the closed loop and restoring predictable `Qy` trade-offs.

### 5.5 Kalman Observer Convergence & Startup Clamping
* **Problem:** At $t = 0\text{ s}$, the Simscape gravity-drop transient biased the lightly damped, unmeasured tire-deflection state $\hat{x}_3$ ($k_t = 70{,}000$, $b_t = 50$), causing a multi-second chassis dip (`rattle = 27.9–48.3 mm`).
* **Resolution:** Used the current-estimator innovation gain $M_{\text{kf}}$, aligned `u_prev` with the $10\text{ ms}$ ZOH, tuned $R_n = \text{diag}([(0.002)^2,\, (0.15)^2])$, augmented process noise across all 4 states ($G_{\text{kf}} = [B_{d,w},\, I_4]$), and clamped $\hat{x} = \mathbf{0}$ for $t < 1.0\text{ s}$. With startup gated out, the observer settled cleanly for $t > 2\text{ s}$ (`3.5649 m/s²` accel, `9.80 mm` rattle, `5.61 mm` tire, `82.15 N` RMS force).

---

## 6. SIL Verification (`ert.tlc`) & STM32 HIL Status

* **Code Generation (`rtwbuild`):** Built atomic subsystem `LQR_Kalman_ECU` ($T_s = 0.01\text{ s}$, `%#codegen`) from `suspension_v4_kalman` using Embedded Coder (`ert.tlc`, temporary build fixed step `0.001 s` dividing both the `0.001 s` white-noise blocks and `0.01 s` controller), producing `LQR_Kalman_ECU.c`, `LQR_Kalman_ECU.h`, and `LQR_Kalman_ECU_data.c`.
* **MIL vs. SIL Equivalence:** Verified compiled C execution against Simulink MIL under $2\times 1$ sensor excitation (`[0.02*sin(10t); 2.5*sin(12t + 0.5)]` at `0.01 s`):
  '''
  Max MIL vs SIL Divergence: 0.000e+00   (Requirement: < 1.000e-06 — PASS)
  '''
  * **Next Hardware Step:** Export final `ProdHWDeviceType = 'ARM Compatible->ARM Cortex-M'` C files for STM32L476RG + ESP32 CAN HIL execution.

---

## 7. Complete Iteration Log & Archives

* **Earlier v3 Step-Response PID Archive:** [`docs/archive_v3_step_response.md`](docs/archive_v3_step_response.md) — initial v2/v3 physical plant setup, Simulink architecture diagrams (`suspension_v2.png`, `suspension_v3_tire.png`), and `0.01 m` step-input cursor measurements (`P=30, I=1, D=110`).

<details>
<summary><strong>Click to expand all 32 ISO 8608 Class C simulation runs (Passive, PID/PD, LQR, & Kalman)</strong></summary>

### A. Passive & PID / PD Sweeps

| Run / Gains | Accel ($\text{m/s}^2$) | Rattle ($\text{m}$) | Tire ($\text{m}$) | $F_{\text{rms}}$ ($\text{N}$) | $F_{\text{pk}}$ ($\text{N}$) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Passive (`0 N`) | `3.8967` | `0.01189` | `0.00580` | `0.00` | `0.00` |
| PID (`3, 0, 55`) | `4.0501` | `0.01188` | `0.00555` | `46.22` | `194.49` |
| PID (`3, 0, 110`) | `4.2350` | `0.01186` | `0.00532` | `90.97` | `379.49` |
| PID (`20, 0, 300`) | `5.0892` | `0.01181` | `0.00470` | `237.52` | `987.94` |
| PID (`30, 0, 450`) | `5.9412` | `0.01193` | `0.00436` | `347.40` | `1438.68` |
| PID (`30, 0, 600`) | `6.8771` | `0.01217` | `0.00411` | `453.85` | `1909.17` |

### B. Early Uncalibrated-Sensor & Unscaled-Rattle LQR Runs

| Run / Weighting (`Qy`) | Context | Accel ($\text{m/s}^2$) | Rattle ($\text{m}$) | Tire ($\text{m}$) | $F_{\text{rms}}$ ($\text{N}$) | $F_{\text{pk}}$ ($\text{N}$) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `lqr_initial_scaled` | `10x` tire `K` w/ `-10.989` sensor scale | `3.8967` | `0.01229` | `0.00580` | `310.04` | `1092.97` |
| `Qy = [1, 0.01, 1]` | Early `Bu` scaling (`Fs = 400`) | `4.7553` | `0.01074` | `0.00495` | `147.30` | `525.58` |
| `Qy = [1, 0.01, 4]` | Early `Bu` scaling (`Fs = 400`) | `4.9264` | `0.01125` | `0.00512` | `165.84` | `645.09` |
| `Qy = [1, 0.01, 10]` | Early `Bu` scaling (`Fs = 400`) | `5.0176` | `0.01147` | `0.00518` | `175.81` | `712.83` |
| `Qy = [1, 0.01, 10]` (var.) | Early `Bu` scaling variant (`Fs = 400`) | `5.8546` | `0.01306` | `0.00562` | `254.68` | `1123.40` |
| `Qy = [3, 0.01, 4]` | Early `Bu` scaling (`Fs = 400`) | `6.3512` | `0.00943` | `0.00490` | `341.64` | `1346.81` |
| `Qy = [1, 0.01, 4]` (raw norm) | Raw `0.00112 m` rattle norm | `4.6897` | `0.00081` | `0.00488` | `232.60` | `836.00` |
| `Qy = [1, 0.01, 1]` (raw norm) | Raw `0.00112 m` rattle norm | `4.7885` | `0.00082` | `0.00468` | `228.90` | `808.20` |

### C. World-Z Frame (`0.01189 m` Norm) Before `bs_eff = 400` Tuning

| Run / Weighting (`Qy`) | Gain Vector (`K` / `Kd`) | Accel ($\text{m/s}^2$) | Rattle ($\text{m}$) | Tire ($\text{m}$) | $F_{\text{rms}}$ ($\text{N}$) | $F_{\text{pk}}$ ($\text{N}$) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `Qy = [1, 1, 1]` | `[-4572.5, -98.0, -885.8, 672.9]` | `5.4490` | `0.01172` | `0.00474` | `227.04` | `765.04` |
| `Qy = [1, 0.01, 1]` | `[-11678.8, -404.3, -4041.3, 678.0]` | `5.4537` | `0.00905` | `0.00469` | `259.06` | `957.88` |
| `Qy = [1, 0.01, 4]` | `[-11678.8, -334.0, -18195.0, 513.0]` | `5.4070` | `0.00887` | `0.00487` | `261.77` | `991.79` |
| `Qy = [1, 0.01, 10]` | `[-11678.8, -235.0, -40110.0, 312.0]` | `5.5893` | `0.00857` | `0.00521` | `305.44` | `1150.65` |
| `Qy = [3, 0.01, 4]` | `[-14377.0, -555.0, -6762.0, 763.0]` | `5.6239` | `0.00836` | `0.00470` | `291.29` | `1075.69` |
| `Qy = [3, 0.01, 1]` | `[-14377.0, -580.0, -642.0, 877.0]` | `5.7254` | `0.00850` | `0.00465` | `299.52` | `1087.00` |
| `Qy = [3, 0.01, 1]` (bad sign) | Erroneous `-1` on uncalibrated `K` | `12.8948` | `0.05900` | `0.05636` | `2805.64` | `3200.00` |
| `Qy = [0.1, 0.01, 1]` | `[-3905.0, 40.0, -20589.0, 136.0]` | `4.6819` | `0.01147` | `0.00541` | `150.57` | `591.86` |
| Discrete `Run B` | `Kd ≈ [-12462, -513, 789, 743]` | `5.4366` | `0.00871` | `0.00463` | `263.39` | `965.23` |

### D. Tuned 3-D Effective Damping (`bs_eff = 400`) LQR & Kalman Runs

| Run / Configuration | Notes | Accel ($\text{m/s}^2$) | Rattle ($\text{m}$) | Tire ($\text{m}$) | $F_{\text{rms}}$ ($\text{N}$) | $F_{\text{pk}}$ ($\text{N}$) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `Qy = [1, 0.01, 1]` | Comfort-weighted full-state LQR | `2.4796` | `0.01120` | `0.00728` | `188.90` | `738.20` |
| `Qy = [1, 0.01, 10]` | `Kd = [-13616.5, 141.4, -12711.4, -208.4]` | `3.4937` | `0.00982` | `0.00539` | `131.61` | `478.35` |
| `Qy = [4, 0.01, 50]` | `Fs = 400` sweep | `3.6123` | `0.01045` | `0.00523` | `160.05` | `631.13` |
| `Qy = [4, 0.01, 70]` | `Fs = 400` sweep | `3.7973` | `0.01062` | `0.00504` | `174.63` | `695.86` |
| `Qy = [4, 0.01, 80]` | `Fs = 400` sweep | `3.8704` | `0.01071` | `0.00497` | `181.33` | `724.82` |
| `Qy = [4, 0.01, 100]` | `Fs = 400` sweep | `3.9921` | `0.01089` | `0.00486` | `193.45` | `774.08` |
| `Qy = [1, 0.01, 50]` | Matched road-holding LQR (`Fs = 400`) | `4.3425` | `0.01007` | `0.00461` | `209.33` | `805.09` |
| Kalman (pre-fix) | Before `Rn` & startup clamp (dipped) | `3.9774` | `0.02792` | `0.00554` | — | — |
| Kalman (polarity check) | Switch & `body_accel` check | `7.0250` | `0.01281` | `0.00668` | `0.00` | `3200.00` |
| Kalman (un-clamped) | `Rn = diag([(0.002)^2, (0.5)^2])`, `t > 2 s` | `3.8931` | `0.04827` | `0.00559` | `1091.48` | `3200.00` |
| Kalman (`Rn = 0.0005^2`) | $\hat{x}=\mathbf{0}$ for $t < 1.0\text{ s}$, `t > 2 s` | `3.5778` | `0.00972` | `0.00558` | `89.70` | `354.61` |
| **Kalman (final, `t > 2 s`)** | `Rn = diag([(0.002)^2, (0.15)^2])`, $\hat{x}=\mathbf{0}$ for $t < 1.0\text{ s}$ | **`3.5649`** | **`0.00980`** | **`0.00561`** | **`82.15`** | **`331.05`** |

</details>

---

## 8. Design & Debugging Q&A Reference

1. **ISO 8608 Road & PID Structure:** ISO 8608 provides a speed-coupled ($v$) stochastic surface exciting both body bounce ($\sim 1\text{–}1.5\text{ Hz}$) and wheel hop ($\sim 10\text{–}12\text{ Hz}$). Using a standard **PID Controller** block (`Internal` gains, filtered derivative) on tire deflection avoids step derivative kick and numerical differentiation noise.
2. **Sensor Scaling (`-0.091`) & Frame Orientation:** Measuring along a slanted strut or spinning wheel introduced a `-0.091` geometric factor and sign inversion; anchoring `Transform_Sensor1` between `upright_1_RIGID` and `chassis_frame_1_RIGID` in **World Z** restored unity scaling (`scale = 1.000`, `corr = 1.000`).
3. **Actuator Polarity & 3-D Damping (`bs_eff = 400`):** Static force tests confirmed positive joint force compressed the suspension opposite to $B_u$ (fixed with `Gain = -1`), and gain-by-gain isolation showed nominal $b_s = 1150$ velocity gains over-canceled 3-D linkage damping because the angled coilover provides softer vertical resistance at the wheel, resolved by tuning $b_{s,\text{eff}} = 400\text{ N}\cdot\text{s/m}$.
4. **Kalman Observer Startup & Covariances:** Tuning $R_n = \text{diag}([(0.002)^2,\, (0.15)^2])$, augmenting $G_{\text{kf}} = [B_{d,w},\, I_4]$, and clamping $\hat{x} = \mathbf{0}$ during the $t < 1.0\text{ s}$ gravity-drop transient eliminated startup bias on $\hat{x}_3$ so the closed loop settled cleanly for $t > 2\text{ s}$ (`3.5649 m/s²` accel, `9.80 mm` rattle, `5.61 mm` tire, `82.15 N` RMS).
5. **Embedded Coder (`ert.tlc`) & SIL Equivalence:** Building atomic subsystem `LQR_Kalman_ECU` ($T_s = 0.01\text{ s}$) with a temporary `0.001 s` fixed-step divisor generated standalone ANSI C with `0.000e+00` MIL-vs.-SIL divergence (`< 1e-6`).

---

## 9. How to Reproduce

1. Run the MATLAB initialization script (`ms = 39.96`, `mu = 10.43`, `bs_eff = 400`, `Ts = 0.01`) to compute `Kd` and `M_kf`.
2. Connect the target controller path (`0 N` Passive, `PD 20/0/300`, `Full-State LQR`, or `LQR_Kalman_ECU`) in `suspension_v4_kalman` and run the $30\text{ s}$ ISO 8608 Class C simulation (`Seed = 42`, $v = 20\text{ m/s}$), saving outputs to `out_pas`, `out_pd`, `out_lqr`, and `out_kf`.
