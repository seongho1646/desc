#!/usr/bin/env python3
"""
Trajectory evaluation metrics for comparing event camera odometry with ground truth

Implements standard metrics:
- ATE (Absolute Trajectory Error)
- RPE (Relative Pose Error)
- Translation/Rotation errors
"""

import numpy as np
from typing import Dict, List, Tuple, Optional
from pathlib import Path
import json
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares


class TrajectoryMetrics:
    """Compute evaluation metrics for trajectory comparison"""

    def __init__(self):
        self.gt_poses = []
        self.est_poses = []
        self.gt_timestamps = []
        self.est_timestamps = []

    def load_trajectory_tum(self, file_path: Path, is_ground_truth: bool = False):
        """
        Load trajectory from TUM format file

        TUM format: timestamp x y z qx qy qz qw
        """

        print(f"Loading trajectory from {file_path}")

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
                                     float(parts[6]), float(parts[7])])  # qx qy qz qw

                pose = {
                    'timestamp': timestamp,
                    'position': position,
                    'quaternion': quaternion  # [qx, qy, qz, qw]
                }

                poses.append(pose)
                timestamps.append(timestamp)

        if is_ground_truth:
            self.gt_poses = poses
            self.gt_timestamps = np.array(timestamps)
        else:
            self.est_poses = poses
            self.est_timestamps = np.array(timestamps)

        print(f"✓ Loaded {len(poses)} poses")

        return poses

    def align_trajectories(self) -> Tuple[List, List]:
        """
        Align estimated trajectory with ground truth using timestamps

        Returns temporally aligned pose pairs
        """

        print("Aligning trajectories...")

        aligned_gt = []
        aligned_est = []

        # For each estimated pose, find closest ground truth pose
        for est_pose in self.est_poses:
            est_t = est_pose['timestamp']

            # Find closest GT timestamp
            idx = np.searchsorted(self.gt_timestamps, est_t)

            if idx == 0:
                gt_pose = self.gt_poses[0]
            elif idx >= len(self.gt_poses):
                gt_pose = self.gt_poses[-1]
            else:
                # Linear interpolation
                t0, t1 = self.gt_timestamps[idx-1], self.gt_timestamps[idx]
                p0, p1 = self.gt_poses[idx-1], self.gt_poses[idx]

                alpha = (est_t - t0) / (t1 - t0) if t1 != t0 else 0.0

                # Interpolate position
                pos = p0['position'] + alpha * (p1['position'] - p0['position'])

                # Interpolate rotation using SLERP
                q0 = Rotation.from_quat(p0['quaternion'])
                q1 = Rotation.from_quat(p1['quaternion'])
                q_interp = Rotation.from_quat(
                    self._slerp(q0.as_quat(), q1.as_quat(), alpha)
                )

                gt_pose = {
                    'timestamp': est_t,
                    'position': pos,
                    'quaternion': q_interp.as_quat()
                }

            aligned_gt.append(gt_pose)
            aligned_est.append(est_pose)

        print(f"✓ Aligned {len(aligned_gt)} pose pairs")

        return aligned_gt, aligned_est

    def compute_se3_alignment(self, src_poses: List, dst_poses: List) -> Tuple[np.ndarray, np.ndarray, float]:
        """
        Compute SE(3) alignment (Sim(3): R, t, s) from source to destination

        Returns: (R, t, s) where aligned_src = s * R @ src + t
        """

        # Extract positions
        src_positions = np.array([p['position'] for p in src_poses])
        dst_positions = np.array([p['position'] for p in dst_poses])

        # Compute centroids
        src_centroid = np.mean(src_positions, axis=0)
        dst_centroid = np.mean(dst_positions, axis=0)

        # Center the points
        src_centered = src_positions - src_centroid
        dst_centered = dst_positions - dst_centroid

        # Compute scale
        src_scale = np.sqrt(np.sum(src_centered ** 2) / len(src_centered))
        dst_scale = np.sqrt(np.sum(dst_centered ** 2) / len(dst_centered))
        s = dst_scale / src_scale

        # Normalize
        src_normalized = src_centered / src_scale
        dst_normalized = dst_centered / dst_scale

        # Compute rotation using SVD
        H = src_normalized.T @ dst_normalized
        U, _, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T

        # Ensure proper rotation
        if np.linalg.det(R) < 0:
            Vt[-1, :] *= -1
            R = Vt.T @ U.T

        # Compute translation
        t = dst_centroid - s * (R @ src_centroid)

        return R, t, s

    def compute_ate(self, aligned_gt: List, aligned_est: List,
                   align_se3: bool = True) -> Dict:
        """
        Compute Absolute Trajectory Error (ATE)

        Args:
            aligned_gt: Ground truth poses
            aligned_est: Estimated poses
            align_se3: Whether to align trajectories using SE(3)

        Returns:
            Dictionary with ATE statistics
        """

        print("Computing ATE (Absolute Trajectory Error)...")

        # Apply SE(3) alignment if requested
        if align_se3:
            R, t, s = self.compute_se3_alignment(aligned_est, aligned_gt)
            print(f"  SE(3) alignment - Scale: {s:.4f}")
        else:
            R = np.eye(3)
            t = np.zeros(3)
            s = 1.0

        # Compute errors
        translation_errors = []
        rotation_errors = []

        for gt_pose, est_pose in zip(aligned_gt, aligned_est):
            # Apply alignment
            est_pos_aligned = s * (R @ est_pose['position']) + t

            # Translation error
            trans_error = np.linalg.norm(est_pos_aligned - gt_pose['position'])
            translation_errors.append(trans_error)

            # Rotation error
            gt_rot = Rotation.from_quat(gt_pose['quaternion'])
            est_rot = Rotation.from_quat(est_pose['quaternion'])

            # Rotation error in radians
            rot_diff = (gt_rot.inv() * est_rot).as_rotvec()
            rot_error = np.linalg.norm(rot_diff)
            rotation_errors.append(rot_error)

        translation_errors = np.array(translation_errors)
        rotation_errors = np.array(rotation_errors)

        ate_results = {
            'translation': {
                'rmse': float(np.sqrt(np.mean(translation_errors ** 2))),
                'mean': float(np.mean(translation_errors)),
                'median': float(np.median(translation_errors)),
                'std': float(np.std(translation_errors)),
                'min': float(np.min(translation_errors)),
                'max': float(np.max(translation_errors))
            },
            'rotation': {
                'rmse': float(np.sqrt(np.mean(rotation_errors ** 2))),
                'mean': float(np.mean(rotation_errors)),
                'median': float(np.median(rotation_errors)),
                'std': float(np.std(rotation_errors)),
                'min': float(np.min(rotation_errors)),
                'max': float(np.max(rotation_errors))
            },
            'num_poses': len(translation_errors),
            'alignment': {
                'rotation': R.tolist(),
                'translation': t.tolist(),
                'scale': float(s)
            }
        }

        print(f"  Translation RMSE: {ate_results['translation']['rmse']:.4f} m")
        print(f"  Rotation RMSE: {np.degrees(ate_results['rotation']['rmse']):.4f} deg")

        return ate_results

    def compute_rpe(self, aligned_gt: List, aligned_est: List,
                   delta: float = 1.0) -> Dict:
        """
        Compute Relative Pose Error (RPE)

        Args:
            aligned_gt: Ground truth poses
            aligned_est: Estimated poses
            delta: Time delta for relative pose (seconds)

        Returns:
            Dictionary with RPE statistics
        """

        print(f"Computing RPE (Relative Pose Error) with delta={delta}s...")

        translation_errors = []
        rotation_errors = []

        for i in range(len(aligned_gt) - 1):
            # Check time delta
            dt = aligned_gt[i+1]['timestamp'] - aligned_gt[i]['timestamp']

            if abs(dt - delta) > 0.1:  # 100ms tolerance
                continue

            # Ground truth relative pose
            gt_pos_i = aligned_gt[i]['position']
            gt_pos_j = aligned_gt[i+1]['position']
            gt_rot_i = Rotation.from_quat(aligned_gt[i]['quaternion'])
            gt_rot_j = Rotation.from_quat(aligned_gt[i+1]['quaternion'])

            gt_delta_pos = gt_rot_i.inv().apply(gt_pos_j - gt_pos_i)
            gt_delta_rot = gt_rot_i.inv() * gt_rot_j

            # Estimated relative pose
            est_pos_i = aligned_est[i]['position']
            est_pos_j = aligned_est[i+1]['position']
            est_rot_i = Rotation.from_quat(aligned_est[i]['quaternion'])
            est_rot_j = Rotation.from_quat(aligned_est[i+1]['quaternion'])

            est_delta_pos = est_rot_i.inv().apply(est_pos_j - est_pos_i)
            est_delta_rot = est_rot_i.inv() * est_rot_j

            # Compute errors
            trans_error = np.linalg.norm(est_delta_pos - gt_delta_pos)
            translation_errors.append(trans_error)

            rot_diff = (gt_delta_rot.inv() * est_delta_rot).as_rotvec()
            rot_error = np.linalg.norm(rot_diff)
            rotation_errors.append(rot_error)

        translation_errors = np.array(translation_errors)
        rotation_errors = np.array(rotation_errors)

        rpe_results = {
            'translation': {
                'rmse': float(np.sqrt(np.mean(translation_errors ** 2))),
                'mean': float(np.mean(translation_errors)),
                'median': float(np.median(translation_errors)),
                'std': float(np.std(translation_errors)),
                'min': float(np.min(translation_errors)),
                'max': float(np.max(translation_errors))
            },
            'rotation': {
                'rmse': float(np.sqrt(np.mean(rotation_errors ** 2))),
                'mean': float(np.mean(rotation_errors)),
                'median': float(np.median(rotation_errors)),
                'std': float(np.std(rotation_errors)),
                'min': float(np.min(rotation_errors)),
                'max': float(np.max(rotation_errors))
            },
            'num_pairs': len(translation_errors),
            'delta': delta
        }

        print(f"  Translation RMSE: {rpe_results['translation']['rmse']:.4f} m")
        print(f"  Rotation RMSE: {np.degrees(rpe_results['rotation']['rmse']):.4f} deg")

        return rpe_results

    @staticmethod
    def _slerp(q0: np.ndarray, q1: np.ndarray, t: float) -> np.ndarray:
        """Spherical linear interpolation for quaternions"""

        dot = np.dot(q0, q1)

        # Ensure shortest path
        if dot < 0.0:
            q1 = -q1
            dot = -dot

        # Clamp dot product
        dot = np.clip(dot, -1.0, 1.0)

        theta = np.arccos(dot)

        if theta < 1e-6:
            return q0

        sin_theta = np.sin(theta)
        w0 = np.sin((1.0 - t) * theta) / sin_theta
        w1 = np.sin(t * theta) / sin_theta

        return w0 * q0 + w1 * q1


def evaluate_trajectory(gt_file: Path, est_file: Path, output_file: Path,
                       align_se3: bool = True, rpe_delta: float = 1.0):
    """
    Evaluate trajectory and save results

    Args:
        gt_file: Ground truth trajectory (TUM format)
        est_file: Estimated trajectory (TUM format)
        output_file: Output JSON file for results
        align_se3: Whether to align using SE(3)
        rpe_delta: Time delta for RPE computation
    """

    print("="*60)
    print("Trajectory Evaluation")
    print("="*60)
    print(f"Ground truth: {gt_file}")
    print(f"Estimated:    {est_file}")
    print("="*60)
    print()

    metrics = TrajectoryMetrics()

    # Load trajectories
    metrics.load_trajectory_tum(gt_file, is_ground_truth=True)
    metrics.load_trajectory_tum(est_file, is_ground_truth=False)

    # Align trajectories
    aligned_gt, aligned_est = metrics.align_trajectories()

    # Compute metrics
    ate_results = metrics.compute_ate(aligned_gt, aligned_est, align_se3=align_se3)
    rpe_results = metrics.compute_rpe(aligned_gt, aligned_est, delta=rpe_delta)

    # Save results
    results = {
        'ground_truth_file': str(gt_file),
        'estimated_file': str(est_file),
        'ate': ate_results,
        'rpe': rpe_results
    }

    output_file.parent.mkdir(parents=True, exist_ok=True)

    with open(output_file, 'w') as f:
        json.dump(results, f, indent=2)

    print()
    print("="*60)
    print("Evaluation Results")
    print("="*60)
    print(f"\nATE:")
    print(f"  Translation RMSE: {ate_results['translation']['rmse']:.4f} m")
    print(f"  Rotation RMSE:    {np.degrees(ate_results['rotation']['rmse']):.4f} deg")
    print(f"\nRPE (delta={rpe_delta}s):")
    print(f"  Translation RMSE: {rpe_results['translation']['rmse']:.4f} m")
    print(f"  Rotation RMSE:    {np.degrees(rpe_results['rotation']['rmse']):.4f} deg")
    print()
    print(f"✓ Results saved to {output_file}")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Evaluate trajectory against ground truth")

    parser.add_argument("--gt", type=Path, required=True,
                       help="Ground truth trajectory (TUM format)")
    parser.add_argument("--est", type=Path, required=True,
                       help="Estimated trajectory (TUM format)")
    parser.add_argument("--output", type=Path, required=True,
                       help="Output JSON file for results")
    parser.add_argument("--no-align", dest="align", action="store_false",
                       help="Do not align trajectories using SE(3)")
    parser.add_argument("--rpe-delta", type=float, default=1.0,
                       help="Time delta for RPE computation (seconds)")

    args = parser.parse_args()

    evaluate_trajectory(args.gt, args.est, args.output,
                       align_se3=args.align, rpe_delta=args.rpe_delta)
