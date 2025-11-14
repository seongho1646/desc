#!/usr/bin/env python3
"""
Main pipeline for DSEC Event Camera Odometry Evaluation

This script orchestrates the entire evaluation workflow:
1. Download DSEC dataset
2. Extract sensor data from rosbags
3. Generate ground truth poses (LiDAR + GNSS)
4. Run ESVO2 for event camera odometry
5. Evaluate and compare trajectories
6. Generate visualizations
"""

import argparse
import subprocess
import json
from pathlib import Path
from typing import List
import sys


class DSECEvaluationPipeline:
    """Main pipeline for evaluating event camera odometry on DSEC dataset"""

    def __init__(self, config: dict):
        self.config = config
        self.project_root = Path(__file__).parent
        self.sequence_name = config['sequence']

        # Directory paths
        self.data_dir = self.project_root / "data"
        self.raw_dir = self.data_dir / "raw" / self.sequence_name
        self.processed_dir = self.data_dir / "processed" / self.sequence_name
        self.gt_dir = self.data_dir / "gt_pose" / self.sequence_name
        self.event_dir = self.data_dir / "event_pose" / self.sequence_name
        self.results_dir = self.project_root / "results" / self.sequence_name

    def step_1_download_dataset(self):
        """Download DSEC dataset"""

        print("\n" + "="*70)
        print("STEP 1: Download DSEC Dataset")
        print("="*70)

        if self.config.get('skip_download', False):
            print("⊳ Skipping download (already exists)")
            return

        cmd = [
            "python3",
            str(self.project_root / "scripts/download/download_dsec.py"),
            "--sequences", self.sequence_name,
            "--modalities", "events_left", "events_right", "lidar_imu", "calibration",
            "--output-dir", str(self.data_dir / "raw")
        ]

        subprocess.run(cmd, check=True)

    def step_2_extract_sensor_data(self):
        """Extract sensor data from rosbag"""

        print("\n" + "="*70)
        print("STEP 2: Extract Sensor Data from Rosbag")
        print("="*70)

        bag_file = self.raw_dir / "lidar_imu" / "lidar_imu.bag"

        if not bag_file.exists():
            print(f"⚠ Warning: Rosbag not found at {bag_file}")
            print("  Attempting to find bag file...")

            # Search for bag files
            bag_files = list(self.raw_dir.rglob("*.bag"))

            if not bag_files:
                raise FileNotFoundError(f"No rosbag files found in {self.raw_dir}")

            bag_file = bag_files[0]
            print(f"  Found: {bag_file}")

        cmd = [
            "python3",
            str(self.project_root / "scripts/preprocessing/extract_rosbag.py"),
            str(bag_file),
            "--output-dir", str(self.processed_dir),
            "--lidar-topic", self.config.get('lidar_topic', '/velodyne_points'),
            "--imu-topic", self.config.get('imu_topic', '/imu/data'),
            "--gnss-topic", self.config.get('gnss_topic', '/gps/fix')
        ]

        subprocess.run(cmd, check=True)

    def step_3_generate_gt_pose(self):
        """Generate ground truth poses using LiDAR + GNSS"""

        print("\n" + "="*70)
        print("STEP 3: Generate Ground Truth Poses (LiDAR + GNSS)")
        print("="*70)

        # Option 1: Run LIO-SLAM
        if self.config.get('use_lio_slam', True):
            print("Running LIO-SLAM...")

            bag_file = self.raw_dir / "lidar_imu" / "lidar_imu.bag"

            cmd = [
                str(self.project_root / "scripts/gt_generation/run_lio_slam.sh"),
                "--sequence", self.sequence_name,
                "--bag", str(bag_file),
                "--output", str(self.gt_dir),
                "--type", self.config.get('slam_type', 'fast_lio')
            ]

            subprocess.run(cmd, check=True)

        # Option 2: Fuse existing LiDAR odometry with GNSS
        lidar_odom_file = self.gt_dir / "lidar_odometry.json"
        gnss_file = self.processed_dir / "gnss" / "gnss_data.json"

        if lidar_odom_file.exists() and gnss_file.exists():
            print("Fusing LiDAR odometry with GNSS...")

            cmd = [
                "python3",
                str(self.project_root / "src/gt_pose/lidar_gnss_fusion.py"),
                "--lidar-odom", str(lidar_odom_file),
                "--gnss-data", str(gnss_file),
                "--output", str(self.gt_dir / "ground_truth.txt")
            ]

            subprocess.run(cmd, check=True)
        else:
            print("⚠ Warning: LiDAR odometry or GNSS data not found")
            print(f"  Expected: {lidar_odom_file}")
            print(f"  Expected: {gnss_file}")

    def step_4_run_event_odometry(self):
        """Run ESVO2 for event camera odometry"""

        print("\n" + "="*70)
        print("STEP 4: Run Event Camera Odometry (ESVO2)")
        print("="*70)

        events_left = self.raw_dir / "events" / "left" / "events.h5"
        events_right = self.raw_dir / "events" / "right" / "events.h5"
        imu_data = self.processed_dir / "imu" / "imu_data.json"
        calibration = self.raw_dir / "calibration.yaml"

        cmd = [
            str(self.project_root / "scripts/event_odom/run_esvo2.sh"),
            "--sequence", self.sequence_name,
            "--events-left", str(events_left),
            "--events-right", str(events_right),
            "--imu", str(imu_data),
            "--calibration", str(calibration),
            "--output", str(self.event_dir)
        ]

        subprocess.run(cmd, check=True)

    def step_5_evaluate_trajectories(self):
        """Evaluate and compare trajectories"""

        print("\n" + "="*70)
        print("STEP 5: Evaluate Trajectories")
        print("="*70)

        gt_file = self.gt_dir / "ground_truth.txt"
        est_file = self.event_dir / "trajectory.txt"
        metrics_file = self.results_dir / "metrics" / "evaluation_results.json"

        if not gt_file.exists():
            raise FileNotFoundError(f"Ground truth file not found: {gt_file}")

        if not est_file.exists():
            raise FileNotFoundError(f"Estimated trajectory not found: {est_file}")

        cmd = [
            "python3",
            str(self.project_root / "src/evaluation/trajectory_metrics.py"),
            "--gt", str(gt_file),
            "--est", str(est_file),
            "--output", str(metrics_file),
            "--rpe-delta", str(self.config.get('rpe_delta', 1.0))
        ]

        if not self.config.get('align_trajectories', True):
            cmd.append("--no-align")

        subprocess.run(cmd, check=True)

    def step_6_visualize_results(self):
        """Generate visualizations"""

        print("\n" + "="*70)
        print("STEP 6: Generate Visualizations")
        print("="*70)

        gt_file = self.gt_dir / "ground_truth.txt"
        est_file = self.event_dir / "trajectory.txt"
        metrics_file = self.results_dir / "metrics" / "evaluation_results.json"
        plots_dir = self.results_dir / "plots"

        cmd = [
            "python3",
            str(self.project_root / "src/visualization/plot_trajectories.py"),
            "--gt", str(gt_file),
            "--est", str(est_file),
            "--metrics", str(metrics_file),
            "--output-dir", str(plots_dir)
        ]

        subprocess.run(cmd, check=True)

    def run_pipeline(self, steps: List[str] = None):
        """
        Run the complete evaluation pipeline

        Args:
            steps: List of step names to run (default: all steps)
        """

        all_steps = {
            'download': self.step_1_download_dataset,
            'extract': self.step_2_extract_sensor_data,
            'gt_pose': self.step_3_generate_gt_pose,
            'event_odom': self.step_4_run_event_odometry,
            'evaluate': self.step_5_evaluate_trajectories,
            'visualize': self.step_6_visualize_results
        }

        if steps is None:
            steps = list(all_steps.keys())

        print("\n" + "="*70)
        print("DSEC Event Camera Odometry Evaluation Pipeline")
        print("="*70)
        print(f"Sequence: {self.sequence_name}")
        print(f"Steps to run: {', '.join(steps)}")
        print("="*70)

        for step_name in steps:
            if step_name not in all_steps:
                print(f"⚠ Warning: Unknown step '{step_name}', skipping...")
                continue

            try:
                all_steps[step_name]()
            except Exception as e:
                print(f"\n❌ Error in step '{step_name}': {e}")

                if self.config.get('stop_on_error', True):
                    print("\nPipeline stopped due to error")
                    sys.exit(1)
                else:
                    print(f"Continuing to next step...")

        print("\n" + "="*70)
        print("✓ Pipeline Complete!")
        print("="*70)
        print(f"\nResults saved to: {self.results_dir}")
        print(f"  - Metrics: {self.results_dir / 'metrics'}")
        print(f"  - Plots: {self.results_dir / 'plots'}")


def main():
    parser = argparse.ArgumentParser(
        description="DSEC Event Camera Odometry Evaluation Pipeline",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )

    parser.add_argument(
        "--config",
        type=Path,
        help="Configuration file (JSON)"
    )

    parser.add_argument(
        "--sequence",
        type=str,
        default="zurich_city_01_a",
        help="DSEC sequence name"
    )

    parser.add_argument(
        "--steps",
        nargs="+",
        choices=['download', 'extract', 'gt_pose', 'event_odom', 'evaluate', 'visualize', 'all'],
        default=['all'],
        help="Pipeline steps to run"
    )

    parser.add_argument(
        "--skip-download",
        action="store_true",
        help="Skip dataset download"
    )

    parser.add_argument(
        "--slam-type",
        choices=['fast_lio', 'lio_sam'],
        default='fast_lio',
        help="LIO-SLAM type for ground truth"
    )

    args = parser.parse_args()

    # Load or create configuration
    if args.config and args.config.exists():
        with open(args.config, 'r') as f:
            config = json.load(f)
    else:
        config = {
            'sequence': args.sequence,
            'skip_download': args.skip_download,
            'slam_type': args.slam_type,
            'use_lio_slam': True,
            'align_trajectories': True,
            'rpe_delta': 1.0,
            'lidar_topic': '/velodyne_points',
            'imu_topic': '/imu/data',
            'gnss_topic': '/gps/fix',
            'stop_on_error': True
        }

    # Create pipeline
    pipeline = DSECEvaluationPipeline(config)

    # Run pipeline
    steps = None if 'all' in args.steps else args.steps
    pipeline.run_pipeline(steps)


if __name__ == "__main__":
    main()
