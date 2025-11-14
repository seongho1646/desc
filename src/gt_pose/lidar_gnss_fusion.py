#!/usr/bin/env python3
"""
LiDAR-GNSS Fusion for Ground Truth Pose Generation

This module combines LiDAR odometry with RTK GNSS measurements
to generate accurate ground truth poses for the DSEC dataset.
"""

import numpy as np
from typing import List, Dict, Tuple, Optional
from pathlib import Path
import json
from scipy.spatial.transform import Rotation
from pyquaternion import Quaternion


class LidarGnssFusion:
    """Fuses LiDAR odometry with GNSS measurements for GT pose estimation"""

    def __init__(self):
        self.poses = []
        self.timestamps = []
        self.gnss_measurements = []

    def load_lidar_odometry(self, odom_file: Path) -> None:
        """Load LiDAR odometry results (from LIO-SAM, FAST-LIO, etc.)"""

        print(f"Loading LiDAR odometry from {odom_file}")

        with open(odom_file, 'r') as f:
            data = json.load(f)

        for frame in data:
            self.timestamps.append(frame['timestamp'])

            # Pose format: [x, y, z, qw, qx, qy, qz]
            position = np.array(frame['position'])
            orientation = np.array(frame['orientation'])  # quaternion

            pose = {
                'timestamp': frame['timestamp'],
                'position': position,
                'orientation': orientation
            }

            self.poses.append(pose)

        print(f"✓ Loaded {len(self.poses)} odometry poses")

    def load_gnss_data(self, gnss_file: Path) -> None:
        """Load RTK GNSS measurements"""

        print(f"Loading GNSS data from {gnss_file}")

        with open(gnss_file, 'r') as f:
            self.gnss_measurements = json.load(f)

        print(f"✓ Loaded {len(self.gnss_measurements)} GNSS measurements")

    def align_poses_with_gnss(self) -> List[Dict]:
        """
        Align LiDAR odometry with GNSS measurements

        This performs:
        1. Coordinate transformation (ENU/ECEF)
        2. Scale correction (if needed)
        3. Temporal alignment
        """

        if not self.gnss_measurements:
            print("Warning: No GNSS data available, returning LiDAR-only poses")
            return self.poses

        print("Aligning LiDAR odometry with GNSS measurements...")

        # Convert GNSS lat/lon/alt to local ENU coordinates
        gnss_positions = []
        gnss_timestamps = []

        # Use first GNSS measurement as origin
        origin = self.gnss_measurements[0]
        origin_lat = np.radians(origin['latitude'])
        origin_lon = np.radians(origin['longitude'])
        origin_alt = origin['altitude']

        for gnss in self.gnss_measurements:
            enu_pos = self._lla_to_enu(
                gnss['latitude'],
                gnss['longitude'],
                gnss['altitude'],
                origin_lat,
                origin_lon,
                origin_alt
            )

            gnss_positions.append(enu_pos)
            gnss_timestamps.append(gnss['timestamp'])

        gnss_positions = np.array(gnss_positions)
        gnss_timestamps = np.array(gnss_timestamps)

        # Align LiDAR trajectory with GNSS
        lidar_positions = np.array([p['position'] for p in self.poses])
        lidar_timestamps = np.array([p['timestamp'] for p in self.poses])

        # Find transformation between LiDAR and GNSS coordinates
        # Using Umeyama algorithm (Similarity transformation)
        R, t, s = self._compute_alignment(lidar_positions, gnss_positions, gnss_timestamps, lidar_timestamps)

        print(f"Alignment - Scale: {s:.4f}, Translation: {t}")

        # Apply transformation to all poses
        aligned_poses = []

        for pose in self.poses:
            position = pose['position']
            orientation = pose['orientation']

            # Apply similarity transformation
            aligned_position = s * (R @ position) + t

            # Orientation remains the same (assuming no rotation between frames)
            aligned_pose = {
                'timestamp': pose['timestamp'],
                'position': aligned_position.tolist(),
                'orientation': orientation.tolist()
            }

            aligned_poses.append(aligned_pose)

        print(f"✓ Aligned {len(aligned_poses)} poses with GNSS")

        return aligned_poses

    def _lla_to_enu(self, lat: float, lon: float, alt: float,
                    lat0: float, lon0: float, alt0: float) -> np.ndarray:
        """Convert Lat/Lon/Alt to local ENU coordinates"""

        # WGS84 parameters
        a = 6378137.0  # semi-major axis
        b = 6356752.314245  # semi-minor axis
        e2 = 1 - (b**2 / a**2)

        lat_rad = np.radians(lat)
        lon_rad = np.radians(lon)

        # ECEF coordinates
        N = a / np.sqrt(1 - e2 * np.sin(lat_rad)**2)

        x = (N + alt) * np.cos(lat_rad) * np.cos(lon_rad)
        y = (N + alt) * np.cos(lat_rad) * np.sin(lon_rad)
        z = (N * (1 - e2) + alt) * np.sin(lat_rad)

        # Origin ECEF
        N0 = a / np.sqrt(1 - e2 * np.sin(lat0)**2)

        x0 = (N0 + alt0) * np.cos(lat0) * np.cos(lon0)
        y0 = (N0 + alt0) * np.cos(lat0) * np.sin(lon0)
        z0 = (N0 * (1 - e2) + alt0) * np.sin(lat0)

        # ECEF to ENU
        dx = x - x0
        dy = y - y0
        dz = z - z0

        e = -np.sin(lon0) * dx + np.cos(lon0) * dy
        n = -np.sin(lat0) * np.cos(lon0) * dx - np.sin(lat0) * np.sin(lon0) * dy + np.cos(lat0) * dz
        u = np.cos(lat0) * np.cos(lon0) * dx + np.cos(lat0) * np.sin(lon0) * dy + np.sin(lat0) * dz

        return np.array([e, n, u])

    def _compute_alignment(self, src_points: np.ndarray, dst_points: np.ndarray,
                          dst_timestamps: np.ndarray, src_timestamps: np.ndarray) -> Tuple[np.ndarray, np.ndarray, float]:
        """
        Compute similarity transformation (R, t, s) from source to destination
        Using Horn's method / Umeyama algorithm
        """

        # Interpolate destination points to source timestamps
        dst_aligned = []

        for src_t in src_timestamps:
            # Find closest GNSS measurements
            idx = np.searchsorted(dst_timestamps, src_t)

            if idx == 0:
                dst_aligned.append(dst_points[0])
            elif idx >= len(dst_timestamps):
                dst_aligned.append(dst_points[-1])
            else:
                # Linear interpolation
                t0, t1 = dst_timestamps[idx-1], dst_timestamps[idx]
                p0, p1 = dst_points[idx-1], dst_points[idx]

                alpha = (src_t - t0) / (t1 - t0)
                p_interp = p0 + alpha * (p1 - p0)

                dst_aligned.append(p_interp)

        dst_aligned = np.array(dst_aligned)

        # Compute centroids
        src_centroid = np.mean(src_points, axis=0)
        dst_centroid = np.mean(dst_aligned, axis=0)

        # Center the points
        src_centered = src_points - src_centroid
        dst_centered = dst_aligned - dst_centroid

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

        # Ensure proper rotation (det(R) = 1)
        if np.linalg.det(R) < 0:
            Vt[-1, :] *= -1
            R = Vt.T @ U.T

        # Compute translation
        t = dst_centroid - s * (R @ src_centroid)

        return R, t, s

    def save_ground_truth(self, output_file: Path, aligned_poses: List[Dict]) -> None:
        """Save ground truth poses in TUM format"""

        output_file.parent.mkdir(parents=True, exist_ok=True)

        print(f"Saving ground truth poses to {output_file}")

        # TUM format: timestamp x y z qx qy qz qw
        with open(output_file, 'w') as f:
            for pose in aligned_poses:
                t = pose['timestamp']
                pos = pose['position']
                ori = pose['orientation']  # [qw, qx, qy, qz]

                # Convert to TUM format [qx, qy, qz, qw]
                f.write(f"{t:.6f} {pos[0]:.6f} {pos[1]:.6f} {pos[2]:.6f} "
                       f"{ori[1]:.6f} {ori[2]:.6f} {ori[3]:.6f} {ori[0]:.6f}\n")

        print(f"✓ Saved {len(aligned_poses)} poses")

        # Also save in JSON format for easier processing
        json_file = output_file.with_suffix('.json')
        with open(json_file, 'w') as f:
            json.dump(aligned_poses, f, indent=2)

        print(f"✓ Saved JSON format to {json_file}")


def main():
    """Example usage"""

    import argparse

    parser = argparse.ArgumentParser(description="Generate ground truth poses from LiDAR and GNSS")

    parser.add_argument("--lidar-odom", type=Path, required=True,
                       help="LiDAR odometry file (JSON)")
    parser.add_argument("--gnss-data", type=Path, required=True,
                       help="GNSS data file (JSON)")
    parser.add_argument("--output", type=Path, required=True,
                       help="Output ground truth file (TUM format)")

    args = parser.parse_args()

    # Create fusion object
    fusion = LidarGnssFusion()

    # Load data
    fusion.load_lidar_odometry(args.lidar_odom)
    fusion.load_gnss_data(args.gnss_data)

    # Align and generate GT
    aligned_poses = fusion.align_poses_with_gnss()

    # Save results
    fusion.save_ground_truth(args.output, aligned_poses)

    print("\nGround truth generation complete!")


if __name__ == "__main__":
    main()
