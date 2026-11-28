# ⚡ Quickstart Guide: CPU-Optimized MAC-VIO

Get up and running in **under 1 minute** without complex dependencies or GPU setup.

---

## 🚀 1. Run the CPU Benchmark (Verify $< 0.5\text{ ms}$ & 0 MB VRAM)

Verify that the closed-form Huber translation average and decoupled solver run in real time on CPU:

```powershell
# From the cpu_optimized_work directory:
python scripts/benchmark_cpu_speed.py
```

**Expected output:**
- Stage 2 Translation Average: `~0.5 - 0.6 ms`
- Full Decoupled Solver: `< 5.0 ms` (> 200 Hz solver throughput)
- GPU VRAM consumption: **`0.0 MB`** (Pure CPU execution, zero GPU required)

---

## 🔍 2. Test RealSense D435if Camera & IMU Connection

Plug in your Intel RealSense D435if via USB 3.0 and run:

```powershell
python scripts/check_d435if_hardware.py
```

This verifies:
- RGB color stream (640x480 @ 30 FPS)
- Active IR stereo depth stream (640x480 @ 30 FPS)
- High-speed BMI085 gyroscope stream (@ 200 Hz)

---

## 🎥 3. Run Live CPU-Optimized VIO (with Visual HUD & Radar)

Launch live odometry on your RealSense camera:

```powershell
python scripts/live_d435if_vio.py
```

**Important Instructions:**
1. **Hold the camera still for 2.0 seconds** during startup. The system automatically measures 400 gyroscope samples to estimate the initial gyroscope bias ($\mathbf{b}_g$).
2. Once calibrated, the live visual HUD and real-time **X-Z trajectory radar** open automatically.
3. Walk or move the camera through your environment.
4. Press **`q`** in the video window to stop and save the estimated trajectory.

---

## 🧪 4. Run Automated Unit Tests

Verify all 20 numerical regression tests:

```powershell
python -m unittest discover -s tests -v
```

All 20 tests verify:
- Startup static calibration & debiasing
- Lie algebra conversions ($SO(3) \leftrightarrow \mathbb{R}^3$)
- Decoupled rotation fusion & Huber translation solver
- ZUPT stationarity detector & OptiTrack alignment
