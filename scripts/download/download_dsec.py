#!/usr/bin/env python3
"""
DSEC Dataset Downloader
Downloads DSEC dataset sequences including event camera data, LiDAR, and GNSS
"""

import os
import argparse
import subprocess
from pathlib import Path
from typing import List

# DSEC download URLs (update with actual URLs from https://dsec.ifi.uzh.ch/dsec-datasets/download/)
DSEC_BASE_URL = "https://download.ifi.uzh.ch/rpg/DSEC"

# Available sequences
SEQUENCES = [
    "zurich_city_01_a",
    "zurich_city_01_b",
    "zurich_city_01_c",
    "zurich_city_02_a",
    "zurich_city_02_c",
    "zurich_city_02_d",
    "zurich_city_02_e",
    "zurich_city_03_a",
    "zurich_city_04_a",
    "zurich_city_04_b",
    "zurich_city_04_c",
    "zurich_city_04_d",
    "zurich_city_04_e",
    "zurich_city_04_f",
    "zurich_city_05_a",
    "zurich_city_05_b",
]

# Data modalities to download
MODALITIES = {
    "events_left": "events/left/events.zip",
    "events_right": "events/right/events.zip",
    "lidar_imu": "lidar_imu/lidar_imu.zip",
    "calibration": "calibration.zip",
    "timestamps": "timestamps.txt",
}


def download_sequence(sequence: str, output_dir: Path, modalities: List[str]):
    """Download a single DSEC sequence with specified modalities"""

    sequence_dir = output_dir / sequence
    sequence_dir.mkdir(parents=True, exist_ok=True)

    print(f"\n{'='*60}")
    print(f"Downloading sequence: {sequence}")
    print(f"Output directory: {sequence_dir}")
    print(f"{'='*60}\n")

    for modality in modalities:
        if modality not in MODALITIES:
            print(f"Warning: Unknown modality '{modality}', skipping...")
            continue

        # Construct download URL
        relative_path = MODALITIES[modality]
        url = f"{DSEC_BASE_URL}/{sequence}/{relative_path}"

        # Determine output file
        filename = relative_path.split('/')[-1]
        output_file = sequence_dir / filename

        if output_file.exists():
            print(f"✓ {modality} already exists, skipping...")
            continue

        print(f"Downloading {modality}...")
        print(f"  URL: {url}")
        print(f"  Output: {output_file}")

        try:
            # Use wget for robust downloading with resume capability
            cmd = [
                "wget",
                "-c",  # Continue partial downloads
                "-O", str(output_file),
                url
            ]

            subprocess.run(cmd, check=True)
            print(f"✓ {modality} downloaded successfully\n")

        except subprocess.CalledProcessError as e:
            print(f"✗ Failed to download {modality}: {e}\n")
            if output_file.exists():
                output_file.unlink()  # Remove partial file
        except FileNotFoundError:
            print("Error: wget not found. Please install wget.")
            print("  Ubuntu/Debian: sudo apt-get install wget")
            return False

    return True


def extract_archives(sequence_dir: Path):
    """Extract downloaded zip files"""

    print(f"\nExtracting archives in {sequence_dir}...")

    for zip_file in sequence_dir.glob("*.zip"):
        extract_dir = zip_file.parent / zip_file.stem

        if extract_dir.exists():
            print(f"✓ {zip_file.name} already extracted, skipping...")
            continue

        print(f"Extracting {zip_file.name}...")
        try:
            subprocess.run(
                ["unzip", "-q", str(zip_file), "-d", str(extract_dir)],
                check=True
            )
            print(f"✓ Extracted to {extract_dir}")
        except subprocess.CalledProcessError as e:
            print(f"✗ Failed to extract {zip_file.name}: {e}")
        except FileNotFoundError:
            print("Error: unzip not found. Please install unzip.")
            print("  Ubuntu/Debian: sudo apt-get install unzip")
            return False

    return True


def main():
    parser = argparse.ArgumentParser(
        description="Download DSEC dataset sequences",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )

    parser.add_argument(
        "--sequences",
        nargs="+",
        choices=SEQUENCES + ["all"],
        default=["zurich_city_01_a"],
        help="Sequences to download (or 'all' for all sequences)"
    )

    parser.add_argument(
        "--modalities",
        nargs="+",
        choices=list(MODALITIES.keys()) + ["all"],
        default=["all"],
        help="Data modalities to download"
    )

    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(__file__).parent.parent.parent / "data" / "raw",
        help="Output directory for downloaded data"
    )

    parser.add_argument(
        "--extract",
        action="store_true",
        default=True,
        help="Extract downloaded archives"
    )

    parser.add_argument(
        "--no-extract",
        dest="extract",
        action="store_false",
        help="Do not extract downloaded archives"
    )

    args = parser.parse_args()

    # Resolve sequences
    if "all" in args.sequences:
        sequences = SEQUENCES
    else:
        sequences = args.sequences

    # Resolve modalities
    if "all" in args.modalities:
        modalities = list(MODALITIES.keys())
    else:
        modalities = args.modalities

    # Create output directory
    args.output_dir.mkdir(parents=True, exist_ok=True)

    print("DSEC Dataset Downloader")
    print(f"Sequences to download: {len(sequences)}")
    print(f"Modalities: {', '.join(modalities)}")
    print(f"Output directory: {args.output_dir}")

    # Download sequences
    for sequence in sequences:
        success = download_sequence(sequence, args.output_dir, modalities)

        if success and args.extract:
            extract_archives(args.output_dir / sequence)

    print("\n" + "="*60)
    print("Download complete!")
    print("="*60)


if __name__ == "__main__":
    main()
