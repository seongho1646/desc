#!/usr/bin/env python3
"""
Visualize and compare trajectories

Plots ground truth and estimated trajectories with error visualization
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import json
from pathlib import Path
from typing import List, Dict, Optional
import seaborn as sns


def load_trajectory(file_path: Path) -> Dict:
    """Load trajectory from TUM format"""

    poses = []
    timestamps = []

    with open(file_path, 'r') as f:
        for line in f:
            if line.startswith('#'):
                continue

            parts = line.strip().split()
            if len(parts) < 8:
                continue

            timestamp = float(parts[0])
            position = np.array([float(parts[1]), float(parts[2]), float(parts[3])])
            quaternion = np.array([float(parts[4]), float(parts[5]),
                                 float(parts[6]), float(parts[7])])

            poses.append({
                'timestamp': timestamp,
                'position': position,
                'quaternion': quaternion
            })
            timestamps.append(timestamp)

    return {
        'poses': poses,
        'timestamps': np.array(timestamps),
        'positions': np.array([p['position'] for p in poses])
    }


def plot_trajectories_2d(gt_traj: Dict, est_traj: Dict, output_file: Path):
    """Plot 2D top-down view of trajectories"""

    fig, ax = plt.subplots(figsize=(12, 10))

    # Ground truth
    gt_pos = gt_traj['positions']
    ax.plot(gt_pos[:, 0], gt_pos[:, 1], 'g-', linewidth=2, label='Ground Truth', alpha=0.7)
    ax.scatter(gt_pos[0, 0], gt_pos[0, 1], c='green', s=100, marker='o', label='GT Start', zorder=5)
    ax.scatter(gt_pos[-1, 0], gt_pos[-1, 1], c='darkgreen', s=100, marker='s', label='GT End', zorder=5)

    # Estimated
    est_pos = est_traj['positions']
    ax.plot(est_pos[:, 0], est_pos[:, 1], 'r--', linewidth=2, label='Estimated (ESVO2)', alpha=0.7)
    ax.scatter(est_pos[0, 0], est_pos[0, 1], c='red', s=100, marker='o', label='Est Start', zorder=5)
    ax.scatter(est_pos[-1, 0], est_pos[-1, 1], c='darkred', s=100, marker='s', label='Est End', zorder=5)

    ax.set_xlabel('X (m)', fontsize=12)
    ax.set_ylabel('Y (m)', fontsize=12)
    ax.set_title('Trajectory Comparison - Top View', fontsize=14, fontweight='bold')
    ax.legend(fontsize=10)
    ax.grid(True, alpha=0.3)
    ax.axis('equal')

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved 2D trajectory plot: {output_file}")
    plt.close()


def plot_trajectories_3d(gt_traj: Dict, est_traj: Dict, output_file: Path):
    """Plot 3D view of trajectories"""

    fig = plt.figure(figsize=(14, 10))
    ax = fig.add_subplot(111, projection='3d')

    # Ground truth
    gt_pos = gt_traj['positions']
    ax.plot(gt_pos[:, 0], gt_pos[:, 1], gt_pos[:, 2], 'g-', linewidth=2, label='Ground Truth', alpha=0.7)
    ax.scatter(gt_pos[0, 0], gt_pos[0, 1], gt_pos[0, 2], c='green', s=100, marker='o', label='Start')

    # Estimated
    est_pos = est_traj['positions']
    ax.plot(est_pos[:, 0], est_pos[:, 1], est_pos[:, 2], 'r--', linewidth=2, label='Estimated', alpha=0.7)
    ax.scatter(est_pos[0, 0], est_pos[0, 1], est_pos[0, 2], c='red', s=100, marker='o')

    ax.set_xlabel('X (m)', fontsize=12)
    ax.set_ylabel('Y (m)', fontsize=12)
    ax.set_zlabel('Z (m)', fontsize=12)
    ax.set_title('Trajectory Comparison - 3D View', fontsize=14, fontweight='bold')
    ax.legend(fontsize=10)
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved 3D trajectory plot: {output_file}")
    plt.close()


def plot_error_over_time(gt_traj: Dict, est_traj: Dict, output_file: Path):
    """Plot position error over time"""

    # Compute errors
    errors = []
    timestamps = []

    for i, est_pose in enumerate(est_traj['poses']):
        if i >= len(gt_traj['poses']):
            break

        error = np.linalg.norm(est_pose['position'] - gt_traj['poses'][i]['position'])
        errors.append(error)
        timestamps.append(est_pose['timestamp'] - est_traj['timestamps'][0])  # Relative time

    errors = np.array(errors)
    timestamps = np.array(timestamps)

    # Plot
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 10))

    # Error over time
    ax1.plot(timestamps, errors, 'b-', linewidth=1.5, alpha=0.7)
    ax1.fill_between(timestamps, errors, alpha=0.3)
    ax1.set_xlabel('Time (s)', fontsize=12)
    ax1.set_ylabel('Position Error (m)', fontsize=12)
    ax1.set_title('Position Error Over Time', fontsize=14, fontweight='bold')
    ax1.grid(True, alpha=0.3)

    # Error histogram
    ax2.hist(errors, bins=50, color='blue', alpha=0.7, edgecolor='black')
    ax2.axvline(np.mean(errors), color='red', linestyle='--', linewidth=2, label=f'Mean: {np.mean(errors):.4f} m')
    ax2.axvline(np.median(errors), color='green', linestyle='--', linewidth=2, label=f'Median: {np.median(errors):.4f} m')
    ax2.set_xlabel('Position Error (m)', fontsize=12)
    ax2.set_ylabel('Frequency', fontsize=12)
    ax2.set_title('Position Error Distribution', fontsize=14, fontweight='bold')
    ax2.legend(fontsize=10)
    ax2.grid(True, alpha=0.3, axis='y')

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved error analysis plot: {output_file}")
    plt.close()


def plot_error_heatmap(gt_traj: Dict, est_traj: Dict, output_file: Path):
    """Plot error as color-coded trajectory"""

    # Compute errors
    errors = []

    for i, est_pose in enumerate(est_traj['poses']):
        if i >= len(gt_traj['poses']):
            break

        error = np.linalg.norm(est_pose['position'] - gt_traj['poses'][i]['position'])
        errors.append(error)

    errors = np.array(errors)
    est_pos = est_traj['positions'][:len(errors)]

    # Plot
    fig, ax = plt.subplots(figsize=(14, 10))

    scatter = ax.scatter(est_pos[:, 0], est_pos[:, 1], c=errors,
                        cmap='hot_r', s=20, alpha=0.8, edgecolors='none')

    cbar = plt.colorbar(scatter, ax=ax)
    cbar.set_label('Position Error (m)', fontsize=12)

    ax.set_xlabel('X (m)', fontsize=12)
    ax.set_ylabel('Y (m)', fontsize=12)
    ax.set_title('Trajectory Error Heatmap', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3)
    ax.axis('equal')

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved error heatmap: {output_file}")
    plt.close()


def plot_metrics_summary(metrics_file: Path, output_file: Path):
    """Plot summary of evaluation metrics"""

    with open(metrics_file, 'r') as f:
        results = json.load(f)

    ate = results['ate']
    rpe = results['rpe']

    # Create summary plot
    fig, axes = plt.subplots(2, 2, figsize=(16, 12))

    # ATE Translation
    ax = axes[0, 0]
    metrics_trans = ['RMSE', 'Mean', 'Median', 'Std', 'Max']
    values_trans = [
        ate['translation']['rmse'],
        ate['translation']['mean'],
        ate['translation']['median'],
        ate['translation']['std'],
        ate['translation']['max']
    ]

    bars = ax.bar(metrics_trans, values_trans, color='steelblue', alpha=0.7, edgecolor='black')
    ax.set_ylabel('Error (m)', fontsize=12)
    ax.set_title('ATE - Translation Errors', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3, axis='y')

    # Add value labels
    for bar, val in zip(bars, values_trans):
        height = bar.get_height()
        ax.text(bar.get_x() + bar.get_width()/2., height,
               f'{val:.4f}', ha='center', va='bottom', fontsize=10)

    # ATE Rotation
    ax = axes[0, 1]
    values_rot = [
        np.degrees(ate['rotation']['rmse']),
        np.degrees(ate['rotation']['mean']),
        np.degrees(ate['rotation']['median']),
        np.degrees(ate['rotation']['std']),
        np.degrees(ate['rotation']['max'])
    ]

    bars = ax.bar(metrics_trans, values_rot, color='coral', alpha=0.7, edgecolor='black')
    ax.set_ylabel('Error (degrees)', fontsize=12)
    ax.set_title('ATE - Rotation Errors', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3, axis='y')

    for bar, val in zip(bars, values_rot):
        height = bar.get_height()
        ax.text(bar.get_x() + bar.get_width()/2., height,
               f'{val:.2f}°', ha='center', va='bottom', fontsize=10)

    # RPE Translation
    ax = axes[1, 0]
    rpe_metrics = ['RMSE', 'Mean', 'Median', 'Std', 'Max']
    rpe_trans = [
        rpe['translation']['rmse'],
        rpe['translation']['mean'],
        rpe['translation']['median'],
        rpe['translation']['std'],
        rpe['translation']['max']
    ]

    bars = ax.bar(rpe_metrics, rpe_trans, color='mediumseagreen', alpha=0.7, edgecolor='black')
    ax.set_ylabel('Error (m)', fontsize=12)
    ax.set_title(f'RPE - Translation Errors (Δt={rpe["delta"]}s)', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3, axis='y')

    for bar, val in zip(bars, rpe_trans):
        height = bar.get_height()
        ax.text(bar.get_x() + bar.get_width()/2., height,
               f'{val:.4f}', ha='center', va='bottom', fontsize=10)

    # RPE Rotation
    ax = axes[1, 1]
    rpe_rot = [
        np.degrees(rpe['rotation']['rmse']),
        np.degrees(rpe['rotation']['mean']),
        np.degrees(rpe['rotation']['median']),
        np.degrees(rpe['rotation']['std']),
        np.degrees(rpe['rotation']['max'])
    ]

    bars = ax.bar(rpe_metrics, rpe_rot, color='orchid', alpha=0.7, edgecolor='black')
    ax.set_ylabel('Error (degrees)', fontsize=12)
    ax.set_title(f'RPE - Rotation Errors (Δt={rpe["delta"]}s)', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3, axis='y')

    for bar, val in zip(bars, rpe_rot):
        height = bar.get_height()
        ax.text(bar.get_x() + bar.get_width()/2., height,
               f'{val:.2f}°', ha='center', va='bottom', fontsize=10)

    plt.suptitle('Evaluation Metrics Summary', fontsize=16, fontweight='bold', y=0.995)
    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved metrics summary: {output_file}")
    plt.close()


def visualize_all(gt_file: Path, est_file: Path, metrics_file: Path, output_dir: Path):
    """Generate all visualization plots"""

    print("="*60)
    print("Trajectory Visualization")
    print("="*60)
    print()

    output_dir.mkdir(parents=True, exist_ok=True)

    # Load trajectories
    print("Loading trajectories...")
    gt_traj = load_trajectory(gt_file)
    est_traj = load_trajectory(est_file)

    print(f"  GT poses: {len(gt_traj['poses'])}")
    print(f"  Estimated poses: {len(est_traj['poses'])}")
    print()

    # Generate plots
    plot_trajectories_2d(gt_traj, est_traj, output_dir / "trajectory_2d.png")
    plot_trajectories_3d(gt_traj, est_traj, output_dir / "trajectory_3d.png")
    plot_error_over_time(gt_traj, est_traj, output_dir / "error_analysis.png")
    plot_error_heatmap(gt_traj, est_traj, output_dir / "error_heatmap.png")

    if metrics_file.exists():
        plot_metrics_summary(metrics_file, output_dir / "metrics_summary.png")

    print()
    print("="*60)
    print("Visualization complete!")
    print(f"Output directory: {output_dir}")
    print("="*60)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Visualize trajectory comparison")

    parser.add_argument("--gt", type=Path, required=True,
                       help="Ground truth trajectory (TUM format)")
    parser.add_argument("--est", type=Path, required=True,
                       help="Estimated trajectory (TUM format)")
    parser.add_argument("--metrics", type=Path,
                       help="Metrics JSON file")
    parser.add_argument("--output-dir", type=Path, required=True,
                       help="Output directory for plots")

    args = parser.parse_args()

    visualize_all(args.gt, args.est, args.metrics, args.output_dir)
