#!/usr/bin/env python3
"""
Convert DSEC dataset format to rosbag for ESVO2

DSEC stores events in HDF5 format, but ESVO2 expects ROS messages.
This script converts DSEC event data to rosbag format compatible with ESVO2.
"""

import h5py
import numpy as np
import json
from pathlib import Path
from typing import Optional
import argparse

try:
    import rosbag
    import rospy
    from dvs_msgs.msg import EventArray, Event
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Header
except ImportError:
    print("Warning: ROS packages not available")
    print("Install with: pip install --extra-index-url https://rospypi.github.io/simple/ rospy rosbag sensor_msgs dvs_msgs")


def load_events_from_h5(h5_file: Path) -> dict:
    """Load events from DSEC HDF5 file"""

    print(f"Loading events from {h5_file}")

    with h5py.File(h5_file, 'r') as f:
        events = {
            'x': f['events/x'][:],
            'y': f['events/y'][:],
            't': f['events/t'][:],  # microseconds
            'p': f['events/p'][:]   # polarity
        }

        # Get time offset if available
        if 't_offset' in f:
            t_offset = f['t_offset'][()]
            events['t'] += t_offset

    print(f"✓ Loaded {len(events['x'])} events")

    return events


def events_to_rosbag(events: dict, output_bag: Path, topic: str = "/dvs/events",
                     start_time: float = 0.0):
    """Convert events to ROS EventArray messages and write to rosbag"""

    print(f"Converting events to rosbag: {topic}")

    # Group events into time windows (e.g., 10ms windows)
    window_size_us = 10000  # 10ms

    # Convert timestamps from microseconds to seconds
    timestamps_us = events['t']
    timestamps_s = timestamps_us / 1e6 + start_time

    # Find time range
    min_time = timestamps_us.min()
    max_time = timestamps_us.max()

    num_windows = int((max_time - min_time) / window_size_us) + 1

    with rosbag.Bag(str(output_bag), 'w') as bag:

        for i in range(num_windows):
            window_start = min_time + i * window_size_us
            window_end = window_start + window_size_us

            # Get events in this window
            mask = (timestamps_us >= window_start) & (timestamps_us < window_end)

            if not np.any(mask):
                continue

            # Create EventArray message
            event_array = EventArray()
            event_array.header = Header()
            event_array.header.stamp = rospy.Time.from_sec(window_start / 1e6 + start_time)
            event_array.header.frame_id = "dvs"

            event_array.width = 640
            event_array.height = 480

            # Add events
            for j in np.where(mask)[0]:
                event = Event()
                event.x = int(events['x'][j])
                event.y = int(events['y'][j])
                event.ts = rospy.Time.from_sec(timestamps_s[j])
                event.polarity = bool(events['p'][j])

                event_array.events.append(event)

            # Write to bag
            bag.write(topic, event_array, event_array.header.stamp)

            if (i + 1) % 100 == 0:
                print(f"  Processed {i + 1}/{num_windows} windows...")

    print(f"✓ Wrote events to {output_bag}")


def add_imu_to_rosbag(imu_data: list, bag_path: Path, topic: str = "/imu/data"):
    """Add IMU data to existing rosbag"""

    print(f"Adding IMU data to rosbag: {topic}")

    with rosbag.Bag(str(bag_path), 'a') as bag:

        for i, imu_msg in enumerate(imu_data):
            # Create IMU message
            imu = Imu()
            imu.header = Header()
            imu.header.stamp = rospy.Time.from_sec(imu_msg['timestamp'])
            imu.header.frame_id = "imu"

            # Angular velocity
            imu.angular_velocity.x = imu_msg['angular_velocity'][0]
            imu.angular_velocity.y = imu_msg['angular_velocity'][1]
            imu.angular_velocity.z = imu_msg['angular_velocity'][2]

            # Linear acceleration
            imu.linear_acceleration.x = imu_msg['linear_acceleration'][0]
            imu.linear_acceleration.y = imu_msg['linear_acceleration'][1]
            imu.linear_acceleration.z = imu_msg['linear_acceleration'][2]

            # Orientation (if available)
            if 'orientation' in imu_msg and imu_msg['orientation']:
                imu.orientation.w = imu_msg['orientation'][0]
                imu.orientation.x = imu_msg['orientation'][1]
                imu.orientation.y = imu_msg['orientation'][2]
                imu.orientation.z = imu_msg['orientation'][3]

            bag.write(topic, imu, imu.header.stamp)

            if (i + 1) % 1000 == 0:
                print(f"  Processed {i + 1}/{len(imu_data)} IMU messages...")

    print(f"✓ Added {len(imu_data)} IMU messages")


def convert_dsec_to_esvo2_bag(events_left: str, events_right: str,
                              imu_data: str, calibration: str,
                              output_bag: str):
    """
    Convert DSEC dataset to ESVO2-compatible rosbag

    Args:
        events_left: Path to left event camera HDF5 file
        events_right: Path to right event camera HDF5 file
        imu_data: Path to IMU data JSON file
        calibration: Path to calibration YAML file
        output_bag: Output rosbag path
    """

    output_bag = Path(output_bag)

    # Load events
    if events_left:
        events_l = load_events_from_h5(Path(events_left))
        events_to_rosbag(events_l, output_bag, topic="/dvs/left/events")

    if events_right:
        events_r = load_events_from_h5(Path(events_right))
        # Append to existing bag
        events_to_rosbag(events_r, output_bag, topic="/dvs/right/events")

    # Load and add IMU data
    if imu_data and Path(imu_data).exists():
        with open(imu_data, 'r') as f:
            imu_msgs = json.load(f)

        add_imu_to_rosbag(imu_msgs, output_bag)

    print(f"\n✓ Conversion complete: {output_bag}")


def main():
    parser = argparse.ArgumentParser(
        description="Convert DSEC dataset to ESVO2-compatible rosbag"
    )

    parser.add_argument("--events-left", type=Path, required=True,
                       help="Left event camera HDF5 file")
    parser.add_argument("--events-right", type=Path, required=True,
                       help="Right event camera HDF5 file")
    parser.add_argument("--imu", type=Path, required=True,
                       help="IMU data JSON file")
    parser.add_argument("--calibration", type=Path,
                       help="Camera calibration YAML file")
    parser.add_argument("--output", type=Path, required=True,
                       help="Output rosbag file")

    args = parser.parse_args()

    convert_dsec_to_esvo2_bag(
        str(args.events_left),
        str(args.events_right),
        str(args.imu),
        str(args.calibration) if args.calibration else None,
        str(args.output)
    )


if __name__ == "__main__":
    main()
