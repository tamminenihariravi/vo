# 🗺️ Presentation Slides to Python Code Mapping

This guide connects every mathematical equation and concept from your presentation (`mac_rgbd_vio_presentation.pdf`) directly to the exact file, class, and line number in `cpu_optimized_work/src/`.

---

## 📌 Slide 10: RealSense Active Stereo Depth Uncertainty Model

| Slide Equation | Physical Meaning | Code Location |
| :--- | :--- | :--- |
| $\sigma_d = \alpha_0 + \alpha_1 d^2$ | Quadratic axial depth noise for active IR stereo baseline ($B = 50\text{ mm}$, $f \approx 607\text{ px}$, $\alpha_1 = 0.0015\text{ m}^{-1}$) | [`src/metric_covariance.py`](../src/metric_covariance.py#L58-L63) (`compute_depth_uncertainty`) |
| $\sigma_d > \text{max\_depth} \implies 10^6$ | Cut-off threshold at $3.5\text{ m}$ to discard unreliable long-range depth points | [`src/metric_covariance.py`](../src/metric_covariance.py#L60-L61) |
| Parameters $\alpha_0=0.002, \alpha_1=0.0015$ | RealSense D435if calibrated parameters | [`config/d435if_parameters.yaml`](../config/d435if_parameters.yaml#L14-L21) |

---

## 📌 Slide 12: Analytical 3D Spatial Metric Covariance Engine

| Slide Equation | Physical Meaning | Code Location |
| :--- | :--- | :--- |
| $\mathbf{J}_P = \begin{bmatrix} d/f_x & 0 & x_n \\ 0 & d/f_y & y_n \\ 0 & 0 & 1 \end{bmatrix}$ | Analytical Unprojection Jacobian mapping 2D image coordinates and depth to 3D camera space | [`src/metric_covariance.py`](../src/metric_covariance.py#L119-L137) |
| $\mathbf{\Sigma}_{3D} = \mathbf{J}_P \mathbf{\Sigma}_{\text{meas}} \mathbf{J}_P^T$ | Closed-form first-order error propagation (computes exact $3 \times 3$ covariance per feature) | [`src/metric_covariance.py`](../src/metric_covariance.py#L124-L137) |
| $\mathbf{\Sigma}_r = \mathbf{\Sigma}_{\text{ref}} + \mathbf{R} \mathbf{\Sigma}_{\text{curr}} \mathbf{R}^T$ | Combined two-frame correspondence residual uncertainty rotated into reference frame | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L32-L36) (`information`) |
| $\mathbf{\Omega}_i = \mathbf{\Sigma}_{ri}^{-1} = \mathbf{L}^{-T} \mathbf{L}^{-1}$ | Numerically stable metric information matrix via Cholesky decomposition ($C = \mathbf{L} \mathbf{L}^T$) | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L34-L36) |
| Batch Vectorized CPU Engine | Real-time batch evaluation of $N$ points in parallel without loops | [`src/metric_covariance.py`](../src/metric_covariance.py#L140-L207) (`batch_compute`) |

---

## 📌 Slide 13: Pose Graph Optimization on Manifolds

| Slide Concept | Physical Meaning | Code Location |
| :--- | :--- | :--- |
| $\boldsymbol{\omega} \in \mathbb{R}^3 \leftrightarrow \mathbf{R} \in SO(3)$ | Lie algebra mapping between 3D rotation vectors and $3 \times 3$ rotation matrices via Rodrigues formula | [`src/lie.py`](../src/lie.py#L6-L12) (`so3_exp`, `so3_log`) |
| $\mathbf{q} \in \mathbb{R}^4 \leftrightarrow \mathbf{R}$ | Unit quaternion representations avoiding gimbal lock | [`src/lie.py`](../src/lie.py#L23-L34) (`quaternion`, `quat_matrix`) |

---

## 📌 Slide 14: Decoupled 6-DoF Pose Estimation Solver

### 🔹 Stage 1: Fast Rotation Fusion on $SO(3)$
| Slide Equation | Physical Meaning | Code Location |
| :--- | :--- | :--- |
| $\boldsymbol{\omega}_{\text{vis}} = \text{RotVec}(\mathbf{R}_{\text{vis}})$ | 3D visual rotation vector from feature alignment | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L135) |
| $\boldsymbol{\omega}_{\text{imu}} = \text{RotVec}(\Delta \mathbf{R}_{\text{imu}})$ | 3D debiased gyroscope rotation vector integrated at $200\text{ Hz}$ | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L136) |
| $\boldsymbol{\omega}^* = 0.75 \boldsymbol{\omega}_{\text{vis}} + 0.25 \boldsymbol{\omega}_{\text{imu}}$ | Weighted fusion on the Lie algebra tangent space | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L137) |
| $\mathbf{R}^* = \text{Rodrigues}(\boldsymbol{\omega}^*)$ | Exact $3 \times 3$ rotation matrix conversion (guarantees $\mathbf{R}^* \in SO(3)$) | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L138) |

### 🔹 Stage 2: Closed-Form Huber Translation Average
| Slide Equation | Physical Meaning | Code Location |
| :--- | :--- | :--- |
| $\mathbf{d}_i = \mathbf{P}_{\text{ref}, i} - \mathbf{R}^* \mathbf{P}_{\text{curr}, i}$ | Relative displacement vector for correspondence $i$ with $\mathbf{R}^*$ fixed | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L53) |
| $\mathbf{t}^* = \left( \sum_{i=1}^N w_i \mathbf{\Omega}_i \right)^{-1} \left( \sum_{i=1}^N w_i \mathbf{\Omega}_i \mathbf{d}_i \right)$ | Exact conditional closed-form translation average solved as a single $3 \times 3$ system | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L58) |
| $w_i = \min\left(1, \frac{\delta}{s_i}\right), \quad \delta = 2.5$ | Robust Huber weighting suppressing visual outliers | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L38-L41) (`weights`) |
| Iteratively Reweighted Least Squares (IRLS) | Rapid convergence in 2–4 iterations ($< 0.5\text{ ms}$ on CPU) | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L55-L62) |

---

## 📌 Gyroscope Calibration & ZUPT Stationarity

| Physical Operation | Formulation | Code Location |
| :--- | :--- | :--- |
| **Startup Static Calibration** | $2.0\text{ s}$ window ($400$ samples @ $200\text{ Hz}$), variance check $\sigma \le 0.01\text{ rad/s}$ to establish initial bias $\mathbf{b}_g$ | [`src/imu_calibrator.py`](../src/imu_calibrator.py#L27-L52) (`add_startup`) |
| **Real-Time Gyro Debiasing** | $\boldsymbol{\omega}_{\text{corr}} = \boldsymbol{\omega}_{\text{raw}} - \mathbf{b}_g$ | [`src/imu_calibrator.py`](../src/imu_calibrator.py#L54-L57) (`correct`) |
| **ZUPT Motion Detector** | Optical flow $< 0.35\text{ px}$ AND $\lVert \boldsymbol{\omega}_{\text{corr}} \rVert < 0.025\text{ rad/s}$ across 3 consecutive frames | [`src/zupt_detector.py`](../src/zupt_detector.py#L28-L39) (`update`) |
| **Online Bias Tracking** | Exponential filter during stationary periods: $\Delta \mathbf{b}_g = (1 - e^{-\Delta t / 60}) (\bar{\boldsymbol{\omega}} - \mathbf{b}_g)$ | [`src/imu_calibrator.py`](../src/imu_calibrator.py#L59-L67) (`update_stationary`) |
| **Outlier Consensus (>50% Outliers)** | Deterministic 3-point minimal solver RANSAC before non-linear refinement | [`src/decoupled_optimizer.py`](../src/decoupled_optimizer.py#L65-L95) (`consensus`) |
