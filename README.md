# 🚀 CPU-Optimized MAC-VIO (Standalone Workspace)

> **Pure CPU-Based Decoupled 6-DoF Visual-Inertial Odometry**  
> Developed for Intel RealSense D435if Active Stereo RGB-D & High-Rate Gyroscope  
> **0.0 MB GPU VRAM | < 0.5 ms Solver Latency | 30+ FPS Real-Time**

---

## 🎯 Why This Folder Exists

The root repository contains dozens of complex research modules, third-party baselines (DPVO, ORB-SLAM3), large ROS bag recordings, and legacy exploration code.

This folder (`cpu_optimized_work/`) is a **clean, completely self-contained, standalone directory** that holds **only our novel CPU-optimized Visual-Inertial Odometry algorithm**. It contains:
- 🚫 **No PyTorch or CUDA dependencies**
- 🚫 **No heavy C++ builds or ROS wrappers**
- 🚫 **No multi-gigabyte dataset clutter**
- ✅ **100% pure NumPy & OpenCV implementation**
- ✅ **Direct 1-to-1 match with Presentation Slides 10, 12, 13, and 14**

---

## 📂 Directory Layout

```
cpu_optimized_work/
├── README.md                      # This comprehensive guide
├── QUICKSTART.md                  # 1-minute command cheat-sheet
│
├── config/                        # Calibration and tuning parameters
│   ├── d435if_parameters.yaml     # RealSense D435if intrinsics, noise model & weights
│   └── optitrack_calibrated_covariance.yaml # Calibrated covariance parameters
│
├── src/                           # 🧠 Core Algorithmic Engine
│   ├── decoupled_optimizer.py     # Stage 1: Fast SO(3) rotation fusion; Stage 2: Closed-form Huber translation
│   ├── metric_covariance.py       # Analytical J_P Jacobian & active stereo noise propagation
│   ├── imu_calibrator.py          # 2.0s startup static calibration & online bias tracking
│   ├── gyro_preintegration.py     # 200 Hz gyroscope integration into SO(3)
│   ├── zupt_detector.py           # Zero-Velocity Update (ZUPT) stationarity gate
│   ├── keyframe_tracker.py        # Bidirectional LK tracking & reference keyframe manager
│   ├── lie.py                     # Rodrigues formula & Lie group conversions
│   ├── pipeline.py                # End-to-end VIO state machine & pose integrator
│   ├── evaluation.py              # OptiTrack ground truth Umeyama alignment & ATE metrics
│   └── raw_recorder.py            # Background lossless frame/IMU recording engine
│
├── scripts/                       # 🏃 Ready-to-Run Executables
│   ├── benchmark_cpu_speed.py     # Verifies <0.5 ms solver execution & 0.0 MB GPU VRAM
│   ├── check_d435if_hardware.py   # Diagnostic test for RealSense camera & IMU streams
│   ├── live_d435if_vio.py         # Live VIO runner with real-time HUD and X-Z radar
│   ├── run_offline_benchmark.py   # Replay recordings or benchmark against OptiTrack GT
│   └── benchmark_compute.py       # Fine-grained multi-threaded CPU latency profiler
│
├── tests/                         # 🧪 Automated Numerical Regression Suite
│   ├── test_estimation.py         # Tests for calibration, ZUPT, optimizer & tracking
│   ├── test_raw_recorder.py       # Tests for background asynchronous recording
│   ├── test_evaluation_cli.py     # Tests for OptiTrack parsing and metrics
│   └── test_synchronization.py    # Tests for temporal offset estimation
│
└── slides_reference/              # 📊 Academic Reference Materials
    ├── SLIDES_TO_CODE_MAPPING.md  # Detailed equation-to-code line mapping
    └── mac_rgbd_vio_presentation.pdf # 20-slide seminar presentation
```

---

## 🔬 Mathematical Formulation Summary

### 1. Active Stereo Depth Noise (Slide 10)
For an active infrared stereo sensor with baseline $B = 50\text{ mm}$ and focal length $f \approx 607\text{ px}$:
$$\sigma_d = \alpha_0 + \alpha_1 d^2 + \beta \lVert \nabla d \rVert, \quad \alpha_1 = 0.0015\text{ m}^{-1}$$
Implemented in: [`src/metric_covariance.py`](src/metric_covariance.py#L58-L63).

### 2. Analytical Metric Covariance Engine (Slide 12)
Unprojects 2D image coordinates to 3D metric camera coordinates using the analytical Jacobian:
$$\mathbf{J}_P = \begin{bmatrix} d/f_x & 0 & x_n \\ 0 & d/f_y & y_n \\ 0 & 0 & 1 \end{bmatrix}, \quad \mathbf{\Sigma}_{3D} = \mathbf{J}_P \mathbf{\Sigma}_{\text{meas}} \mathbf{J}_P^T$$
Residual correspondence noise rotated into reference frame:
$$\mathbf{\Sigma}_r = \mathbf{\Sigma}_{\text{ref}} + \mathbf{R} \mathbf{\Sigma}_{\text{curr}} \mathbf{R}^T, \quad \mathbf{\Omega}_i = \mathbf{\Sigma}_{ri}^{-1}$$
Implemented in: [`src/metric_covariance.py`](src/metric_covariance.py#L91-L138) and [`src/decoupled_optimizer.py`](src/decoupled_optimizer.py#L32-L36).

### 3. Decoupled 6-DoF Pose Solver (Slide 14)
- **Stage 1 (Fast Rotation Fusion on $SO(3)$)**:
  $$\boldsymbol{\omega}^* = 0.75 \boldsymbol{\omega}_{\text{vis}} + 0.25 \boldsymbol{\omega}_{\text{imu}}, \quad \mathbf{R}^* = \text{Rodrigues}(\boldsymbol{\omega}^*)$$
  Guarantees an exact rotation matrix without drift or numerical collapse.
- **Stage 2 (Closed-Form Huber Translation Average)**:
  With $\mathbf{R}^*$ fixed, the optimal translation is solved in a single $3 \times 3$ linear step:
  $$\mathbf{t}^* = \left( \sum_{i=1}^N w_i \mathbf{\Omega}_i \right)^{-1} \left( \sum_{i=1}^N w_i \mathbf{\Omega}_i \mathbf{d}_i \right), \quad \mathbf{d}_i = \mathbf{P}_{\text{ref}, i} - \mathbf{R}^* \mathbf{P}_{\text{curr}, i}$$
  Robust Huber weights $w_i = \min\left(1, \frac{\delta}{s_i}\right)$ dynamically suppress outliers in $< 0.5\text{ ms}$.
  Implemented in: [`src/decoupled_optimizer.py`](src/decoupled_optimizer.py#L52-L63).

### 4. Gyroscope Bias Calibration & ZUPT Stationarity
- **Startup Calibration**: A $2.0\text{ s}$ stationary window ($400$ samples @ $200\text{ Hz}$) determines initial gyro bias $\mathbf{b}_g$.
- **Online Tracking**: Debiased reading $\boldsymbol{\omega}_{\text{corr}} = \boldsymbol{\omega}_{\text{raw}} - \mathbf{b}_g$.
- **Zero-Velocity Gating (ZUPT)**: Freezes position drift when optical flow $< 0.35\text{ px}$ and gyro magnitude $< 0.025\text{ rad/s}$.
  Implemented in: [`src/imu_calibrator.py`](src/imu_calibrator.py) and [`src/zupt_detector.py`](src/zupt_detector.py).

---

## ⚡ Quickstart Commands

```powershell
# Navigate into the CPU-optimized folder
cd cpu_optimized_work

# 1. Run CPU Solver Speed Benchmark (< 0.5 ms verification)
python scripts/benchmark_cpu_speed.py

# 2. Check RealSense D435if USB Hardware & Streams
python scripts/check_d435if_hardware.py

# 3. Run Live VIO with Visual HUD and Real-Time Radar
python scripts/live_d435if_vio.py

# 4. Run All 20 Unit Tests
python -m unittest discover -s tests -v
```

For complete equation cross-references, see [`slides_reference/SLIDES_TO_CODE_MAPPING.md`](slides_reference/SLIDES_TO_CODE_MAPPING.md).
