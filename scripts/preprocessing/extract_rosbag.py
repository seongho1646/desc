#!/usr/bin/env python3
"""
Extract LiDAR and IMU data from DSEC rosbag files
"""

import os
import argparse
import numpy as np
import yaml
from pathlib import Path
from typing import Dict, List, Tuple
import json

try:
    import rosbag
    from sensor_msgs.msg import PointCloud2, Imu, NavSatFix
    import sensor_msgs.point_cloud2 as pc2
except ImportError:
    print("Warning: rosbag or sensor_msgs not available.")
    print("Install with: pip install --extra-index-url https://rospypi.github.io/simple/ rospy rosbag sensor_msgs")


def extract_lidar_data(bag_path: Path, lidar_topic: str, output_dir: Path) -> List[Dict]:
    """Extract LiDAR point clouds from rosbag"""

    lidar_data = []
    output_dir.mkdir(parents=True, exist_ok=True)

    print(f"Extracting LiDAR data from topic: {lidar_topic}")

    with rosbag.Bag(str(bag_path), 'r') as bag:
        for i, (topic, msg, t) in enumerate(bag.read_messages(topics=[lidar_topic])):
            timestamp = msg.header.stamp.to_sec()

            # Convert PointCloud2 to numpy array
            points = []
            for point in pc2.read_points(msg, skip_nans=True):
                points.append([point[0], point[1], point[2]])

            points = np.array(points, dtype=np.float32)

            # Save point cloud
            pcd_file = output_dir / f"lidar_{i:06d}.npy"
            np.save(pcd_file, points)

            lidar_data.append({
                "index": i,
                "timestamp": timestamp,
                "file": str(pcd_file.name),
                "num_points": len(points)
            })

            if (i + 1) % 100 == 0:
                print(f"  Processed {i + 1} LiDAR frames...")

    print(f"✓ Extracted {len(lidar_data)} LiDAR frames")

    # Save metadata
    metadata_file = output_dir / "lidar_metadata.json"
    with open(metadata_file, 'w') as f:
        json.dump(lidar_data, f, indent=2)

    return lidar_data


def extract_imu_data(bag_path: Path, imu_topic: str, output_dir: Path) -> List[Dict]:
    """Extract IMU measurements from rosbag"""

    imu_data = []

    print(f"Extracting IMU data from topic: {imu_topic}")

    with rosbag.Bag(str(bag_path), 'r') as bag:
        for i, (topic, msg, t) in enumerate(bag.read_messages(topics=[imu_topic])):
            timestamp = msg.header.stamp.to_sec()

            imu_data.append({
                "timestamp": timestamp,
                "angular_velocity": [
                    msg.angular_velocity.x,
                    msg.angular_velocity.y,
                    msg.angular_velocity.z
                ],
                "linear_acceleration": [
                    msg.linear_acceleration.x,
                    msg.linear_acceleration.y,
                    msg.linear_acceleration.z
                ],
                "orientation": [
                    msg.orientation.w,
                    msg.orientation.x,
                    msg.orientation.y,
                    msg.orientation.z
                ]
            })

            if (i + 1) % 1000 == 0:
                print(f"  Processed {i + 1} IMU measurements...")

    print(f"✓ Extracted {len(imu_data)} IMU measurements")

    # Save IMU data
    imu_file = output_dir / "imu_data.json"
    with open(imu_file, 'w') as f:
        json.dump(imu_data, f, indent=2)

    return imu_data


def extract_gnss_data(bag_path: Path, gnss_topic: str, output_dir: Path) -> List[Dict]:
    """Extract GNSS/GPS data from rosbag"""

    gnss_data = []

    print(f"Extracting GNSS data from topic: {gnss_topic}")

    try:
        with rosbag.Bag(str(bag_path), 'r') as bag:
            for i, (topic, msg, t) in enumerate(bag.read_messages(topics=[gnss_topic])):
                timestamp = msg.header.stamp.to_sec()

                gnss_data.append({
                    "timestamp": timestamp,
                    "latitude": msg.latitude,
                    "longitude": msg.longitude,
                    "altitude": msg.altitude,
                    "position_covariance": msg.position_covariance.tolist() if hasattr(msg, 'position_covariance') else None
                })

                if (i + 1) % 100 == 0:
                    print(f"  Processed {i + 1} GNSS measurements...")

        print(f"✓ Extracted {len(gnss_data)} GNSS measurements")

    except Exception as e:
        print(f"Warning: Could not extract GNSS data: {e}")
        return []

    # Save GNSS data
    gnss_file = output_dir / "gnss_data.json"
    with open(gnss_file, 'w') as f:
        json.dump(gnss_data, f, indent=2)

    return gnss_data


def list_topics(bag_path: Path):
    """List all topics in the rosbag"""

    print(f"\nTopics in {bag_path.name}:")
    print("-" * 60)

    with rosbag.Bag(str(bag_path), 'r') as bag:
        info = bag.get_type_and_topic_info()

        for topic, topic_info in info.topics.items():
            print(f"  {topic}")
            print(f"    Type: {topic_info.message_type}")
            print(f"    Count: {topic_info.message_count}")
            print()


def main():
    parser = argparse.ArgumentParser(
        description="Extract sensor data from DSEC rosbag files"
    )

    parser.add_argument(
        "bag_file",
        type=Path,
        help="Path to rosbag file"
    )

    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="Output directory (default: data/processed/<sequence_name>)"
    )

    parser.add_argument(
        "--lidar-topic",
        type=str,
        default="/velodyne_points",
        help="LiDAR topic name"
    )

    parser.add_argument(
        "--imu-topic",
        type=str,
        default="/imu/data",
        help="IMU topic name"
    )

    parser.add_argument(
        "--gnss-topic",
        type=str,
        default="/gps/fix",
        help="GNSS topic name"
    )

    parser.add_argument(
        "--list-topics",
        action="store_true",
        help="List all topics in the bag and exit"
    )

    args = parser.parse_args()

    if not args.bag_file.exists():
        print(f"Error: Bag file not found: {args.bag_file}")
        return

    if args.list_topics:
        list_topics(args.bag_file)
        return

    # Determine output directory
    if args.output_dir is None:
        sequence_name = args.bag_file.parent.name
        args.output_dir = Path(__file__).parent.parent.parent / "data" / "processed" / sequence_name

    args.output_dir.mkdir(parents=True, exist_ok=True)

    print("="*60)
    print("DSEC Rosbag Extractor")
    print("="*60)
    print(f"Bag file: {args.bag_file}")
    print(f"Output directory: {args.output_dir}")
    print()

    # Extract data
    lidar_dir = args.output_dir / "lidar"
    imu_dir = args.output_dir / "imu"
    gnss_dir = args.output_dir / "gnss"

    try:
        lidar_data = extract_lidar_data(args.bag_file, args.lidar_topic, lidar_dir)
        imu_data = extract_imu_data(args.bag_file, args.imu_topic, imu_dir)
        gnss_data = extract_gnss_data(args.bag_file, args.gnss_topic, gnss_dir)

        print("\n" + "="*60)
        print("Extraction complete!")
        print("="*60)
        print(f"LiDAR frames: {len(lidar_data)}")
        print(f"IMU measurements: {len(imu_data)}")
        print(f"GNSS measurements: {len(gnss_data)}")

    except Exception as e:
        print(f"\nError during extraction: {e}")
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    main()
