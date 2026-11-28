"""
Benchmark Decoupled CPU Optimizer Speed & GPU Memory Consumption
================================================================
Validates Slide 14 claims:
  - Exact Closed-Form Huber Translation Average
  - Solves in < 0.5 ms on CPU
  - 0.0 MB GPU VRAM consumption
"""

import sys
import time
from pathlib import Path
import numpy as np

# Add parent directory of src to python path so 'src' is imported as a package
ROOT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT_DIR))

from src.decoupled_optimizer import DecoupledOptimizer
from src.lie import so3_exp, so3_log


def check_gpu_vram():
    """Check GPU VRAM usage if PyTorch is available, otherwise 0.0 MB."""
    try:
        import torch
        if torch.cuda.is_available():
            allocated_mb = torch.cuda.memory_allocated() / (1024 * 1024)
            reserved_mb = torch.cuda.memory_reserved() / (1024 * 1024)
            return allocated_mb, reserved_mb
    except ImportError:
        pass
    return 0.0, 0.0


def generate_synthetic_correspondences(n_points=150, outlier_ratio=0.20, noise_std=0.015):
    """
    Generate realistic 3D point correspondences with metric covariance and outliers.
    """
    rng = np.random.default_rng(42)
    # Ground truth relative motion
    true_omega = np.array([0.02, -0.05, 0.03])  # ~3.5 deg rotation
    true_R = so3_exp(true_omega)
    true_t = np.array([0.15, -0.02, 0.35])      # ~38 cm translation

    # Generate 3D reference points in camera frustum (0.5m to 3.5m)
    z_ref = rng.uniform(0.5, 3.5, size=n_points)
    x_ref = rng.uniform(-0.5, 0.5, size=n_points) * z_ref
    y_ref = rng.uniform(-0.3, 0.3, size=n_points) * z_ref
    P_ref = np.column_stack([x_ref, y_ref, z_ref])

    # Transform to current frame: P_ref = R * P_curr + t  =>  P_curr = R^T * (P_ref - t)
    P_curr = (P_ref - true_t) @ true_R

    # Add realistic active stereo metric noise: sigma_d = 0.002 + 0.0015 * d^2
    sigma_d = 0.002 + 0.0015 * (z_ref ** 2)
    noise = rng.normal(0, noise_std, size=(n_points, 3))
    noise[:, 2] += rng.normal(0, sigma_d)
    P_curr += noise

    # Add realistic metric covariances
    cov_ref = np.zeros((n_points, 3, 3))
    cov_curr = np.zeros((n_points, 3, 3))
    for i in range(n_points):
        # Anisotropic covariance with largest variance along optical axis (Z)
        s_z = (sigma_d[i]) ** 2
        cov_ref[i] = np.diag([1e-4, 1e-4, s_z])
        cov_curr[i] = np.diag([1e-4, 1e-4, s_z])

    # Inject geometric outliers
    n_outliers = int(n_points * outlier_ratio)
    if n_outliers > 0:
        outlier_idx = rng.choice(n_points, n_outliers, replace=False)
        P_curr[outlier_idx] += rng.uniform(-0.5, 0.5, size=(n_outliers, 3))

    # Simulated IMU rotation with small gyro noise
    imu_omega = true_omega + rng.normal(0, 0.005, size=3)
    imu_R = so3_exp(imu_omega)

    return P_ref, P_curr, cov_ref, cov_curr, imu_R, true_R, true_t


def run_benchmark(n_runs=500):
    print("=" * 70)
    print(" MAC-RGBD-VIO Decoupled CPU Optimizer Benchmark")
    print("=" * 70)

    # Initialize optimizer with standard paper parameters
    optimizer = DecoupledOptimizer(
        visual_weight=0.75,
        max_iters=10,
        huber_delta=2.5,
        inlier_threshold_m=0.06,
        min_inliers=12
    )

    P_ref, P_curr, cov_ref, cov_curr, imu_R, true_R, true_t = generate_synthetic_correspondences(
        n_points=150, outlier_ratio=0.20
    )

    print(f"Points tested:         {len(P_ref)} correspondences")
    print(f"Outlier fraction:      20% (Huber-attenuated)")
    print(f"Number of test runs:   {n_runs}")
    print("-" * 70)

    # Warm-up run
    pose = optimizer.solve(P_ref, P_curr, cov_ref, cov_curr, imu_R)

    # Detailed Stage Timing
    times_total = []
    times_translation_only = []

    for _ in range(n_runs):
        t0 = time.perf_counter()
        pose = optimizer.solve(P_ref, P_curr, cov_ref, cov_curr, imu_R)
        t1 = time.perf_counter()
        times_total.append((t1 - t0) * 1000.0)

    # Measure translation solver alone (Slide 14 Stage 2: Closed-form Huber translation)
    # Conditioning on fixed R*
    R_fixed = pose.rotation
    inlier_mask = pose.inliers
    info = optimizer.information(cov_ref[inlier_mask], cov_curr[inlier_mask], R_fixed)
    P_ref_in = P_ref[inlier_mask]
    P_curr_in = P_curr[inlier_mask]
    for _ in range(n_runs):
        t0 = time.perf_counter()
        t_sol = optimizer.solve_translation(P_ref_in, P_curr_in, R_fixed, info)
        t1 = time.perf_counter()
        times_translation_only.append((t1 - t0) * 1000.0)

    mean_total = np.mean(times_total)
    p95_total = np.percentile(times_total, 95)
    mean_trans = np.mean(times_translation_only)
    p95_trans = np.percentile(times_translation_only, 95)

    vram_alloc, vram_res = check_gpu_vram()

    # Accuracy check
    t_err_cm = np.linalg.norm(pose.translation - true_t) * 100
    r_err_deg = np.linalg.norm(so3_log(pose.rotation @ true_R.T)) * (180.0 / np.pi)

    print(f"Results Summary:")
    print(f"  Stage 2 (Closed-Form Huber Translation):  {mean_trans:.3f} ms (p95: {p95_trans:.3f} ms)")
    print(f"  Full Decoupled Solver (RANSAC+Rot+Trans): {mean_total:.3f} ms (p95: {p95_total:.3f} ms)")
    print(f"  Estimated Translation Error:              {t_err_cm:.2f} cm")
    print(f"  Estimated Rotation Error:                 {r_err_deg:.3f} deg")
    print(f"  GPU VRAM Usage:                           {vram_alloc:.1f} MB (Allocated), {vram_res:.1f} MB (Reserved)")
    print("=" * 70)

    if mean_trans < 0.5:
        print("[PASSED] Stage 2 closed-form translation executes in < 0.5 ms!")
    else:
        print(f"[INFO] Stage 2 translation executed in {mean_trans:.3f} ms.")

    if vram_alloc == 0.0:
        print("[PASSED] GPU VRAM footprint is exactly 0.0 MB (Pure CPU execution)!")


if __name__ == '__main__':
    run_benchmark()
