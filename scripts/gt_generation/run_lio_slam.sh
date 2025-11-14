#!/bin/bash
# Run LIO-SLAM (FAST-LIO or LIO-SAM) on DSEC dataset
#
# This script processes rosbag files from DSEC dataset using LIO-SLAM
# to generate LiDAR odometry for ground truth pose generation

set -e

# Configuration
SEQUENCE_NAME=""
BAG_FILE=""
OUTPUT_DIR=""
SLAM_TYPE="fast_lio"  # Options: fast_lio, lio_sam

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Print usage
usage() {
    echo "Usage: $0 [OPTIONS]"
    echo ""
    echo "Options:"
    echo "  -s, --sequence     Sequence name (e.g., zurich_city_01_a)"
    echo "  -b, --bag          Path to rosbag file"
    echo "  -o, --output       Output directory for results"
    echo "  -t, --type         SLAM type: fast_lio or lio_sam (default: fast_lio)"
    echo "  -h, --help         Show this help message"
    echo ""
    echo "Example:"
    echo "  $0 -s zurich_city_01_a -b data/raw/zurich_city_01_a/lidar_imu.bag -o data/gt_pose"
    exit 1
}

# Parse arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        -s|--sequence)
            SEQUENCE_NAME="$2"
            shift 2
            ;;
        -b|--bag)
            BAG_FILE="$2"
            shift 2
            ;;
        -o|--output)
            OUTPUT_DIR="$2"
            shift 2
            ;;
        -t|--type)
            SLAM_TYPE="$2"
            shift 2
            ;;
        -h|--help)
            usage
            ;;
        *)
            echo "Unknown option: $1"
            usage
            ;;
    esac
done

# Check required arguments
if [ -z "$SEQUENCE_NAME" ] || [ -z "$BAG_FILE" ] || [ -z "$OUTPUT_DIR" ]; then
    echo -e "${RED}Error: Missing required arguments${NC}"
    usage
fi

# Check if bag file exists
if [ ! -f "$BAG_FILE" ]; then
    echo -e "${RED}Error: Bag file not found: $BAG_FILE${NC}"
    exit 1
fi

# Create output directory
mkdir -p "$OUTPUT_DIR/$SEQUENCE_NAME"

echo "======================================================================"
echo "Running LIO-SLAM on DSEC Dataset"
echo "======================================================================"
echo "Sequence:    $SEQUENCE_NAME"
echo "Bag file:    $BAG_FILE"
echo "Output dir:  $OUTPUT_DIR/$SEQUENCE_NAME"
echo "SLAM type:   $SLAM_TYPE"
echo "======================================================================"
echo ""

# Run SLAM based on type
case $SLAM_TYPE in
    fast_lio)
        echo -e "${GREEN}Running FAST-LIO...${NC}"

        # Check if FAST-LIO workspace exists
        FASTLIO_WS="${HOME}/catkin_ws"

        if [ ! -d "$FASTLIO_WS" ]; then
            echo -e "${YELLOW}Warning: FAST-LIO workspace not found at $FASTLIO_WS${NC}"
            echo -e "${YELLOW}Please install FAST-LIO first:${NC}"
            echo "  git clone https://github.com/hku-mars/FAST_LIO.git"
            echo "  cd FAST_LIO"
            echo "  catkin_make"
            exit 1
        fi

        # Source ROS and FAST-LIO workspace
        source /opt/ros/noetic/setup.bash
        source $FASTLIO_WS/devel/setup.bash

        # Create FAST-LIO config for DSEC (VLP-16)
        CONFIG_FILE="$OUTPUT_DIR/$SEQUENCE_NAME/fast_lio_dsec.yaml"

        cat > "$CONFIG_FILE" << 'EOF'
common:
    lid_topic:  "/velodyne_points"
    imu_topic:  "/imu/data"
    time_sync_en: false
    time_offset_lidar_to_imu: 0.0

preprocess:
    lidar_type: 1  # 1: Velodyne, 2: Ouster, 3: Livox
    scan_line: 16  # VLP-16
    scan_rate: 10  # 10 Hz
    timestamp_unit: 0  # 0: second, 1: millisecond, 2: microsecond, 3: nanosecond

mapping:
    acc_cov: 0.1
    gyr_cov: 0.1
    b_acc_cov: 0.0001
    b_gyr_cov: 0.0001
    det_range: 100.0
    fov_degree: 360
    cube_side_length: 1000
    runtime_pos_log_enable: true

publish:
    path_en: true
    scan_publish_en: true
    dense_publish_en: false
    scan_bodyframe_pub_en: false

pcd_save:
    pcd_save_en: true
    interval: -1
EOF

        # Run FAST-LIO
        echo -e "${GREEN}Launching FAST-LIO with rosbag...${NC}"

        roslaunch fast_lio mapping_velodyne.launch \
            config_file:="$CONFIG_FILE" \
            rviz:=false &

        ROSLAUNCH_PID=$!

        sleep 5  # Wait for FAST-LIO to initialize

        # Play rosbag
        rosbag play "$BAG_FILE" --clock

        # Wait a bit for processing to complete
        sleep 5

        # Kill roslaunch
        kill $ROSLAUNCH_PID

        # Extract trajectory
        echo -e "${GREEN}Extracting trajectory...${NC}"

        # FAST-LIO saves trajectory in PCD save directory
        # Convert to TUM format
        # (This would need additional script to convert FAST-LIO output)

        ;;

    lio_sam)
        echo -e "${GREEN}Running LIO-SAM...${NC}"

        # Similar setup for LIO-SAM
        echo -e "${YELLOW}LIO-SAM integration not yet implemented${NC}"
        echo "Please implement LIO-SAM launch and configuration"
        exit 1
        ;;

    *)
        echo -e "${RED}Error: Unknown SLAM type: $SLAM_TYPE${NC}"
        exit 1
        ;;
esac

echo ""
echo -e "${GREEN}======================================================================"
echo "LIO-SLAM completed successfully!"
echo "======================================================================${NC}"
echo "Output directory: $OUTPUT_DIR/$SEQUENCE_NAME"
echo ""
