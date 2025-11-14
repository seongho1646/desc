#!/bin/bash
# Run ESVO2 on DSEC dataset for event camera odometry estimation
#
# ESVO2: Event-based Stereo Visual-Inertial Odometry
# Repository: https://github.com/NAIL-HNU/ESVO2

set -e

# Configuration
SEQUENCE_NAME=""
EVENTS_LEFT=""
EVENTS_RIGHT=""
IMU_DATA=""
CALIBRATION=""
OUTPUT_DIR=""

# Colors
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

# Print usage
usage() {
    echo "Usage: $0 [OPTIONS]"
    echo ""
    echo "Options:"
    echo "  -s, --sequence       Sequence name"
    echo "  -l, --events-left    Left event camera data (HDF5 file)"
    echo "  -r, --events-right   Right event camera data (HDF5 file)"
    echo "  -i, --imu            IMU data file (JSON)"
    echo "  -c, --calibration    Camera calibration file (YAML)"
    echo "  -o, --output         Output directory"
    echo "  -h, --help           Show this help message"
    echo ""
    exit 1
}

# Parse arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        -s|--sequence) SEQUENCE_NAME="$2"; shift 2 ;;
        -l|--events-left) EVENTS_LEFT="$2"; shift 2 ;;
        -r|--events-right) EVENTS_RIGHT="$2"; shift 2 ;;
        -i|--imu) IMU_DATA="$2"; shift 2 ;;
        -c|--calibration) CALIBRATION="$2"; shift 2 ;;
        -o|--output) OUTPUT_DIR="$2"; shift 2 ;;
        -h|--help) usage ;;
        *) echo "Unknown option: $1"; usage ;;
    esac
done

# Check required arguments
if [ -z "$SEQUENCE_NAME" ] || [ -z "$OUTPUT_DIR" ]; then
    echo -e "${RED}Error: Missing required arguments${NC}"
    usage
fi

# Create output directory
mkdir -p "$OUTPUT_DIR/$SEQUENCE_NAME"

echo "======================================================================"
echo "Running ESVO2 on DSEC Dataset"
echo "======================================================================"
echo "Sequence:         $SEQUENCE_NAME"
echo "Events (Left):    $EVENTS_LEFT"
echo "Events (Right):   $EVENTS_RIGHT"
echo "IMU Data:         $IMU_DATA"
echo "Calibration:      $CALIBRATION"
echo "Output:           $OUTPUT_DIR/$SEQUENCE_NAME"
echo "======================================================================"
echo ""

# Check if ESVO2 workspace exists
ESVO2_WS="${HOME}/esvo2_ws"

if [ ! -d "$ESVO2_WS" ]; then
    echo -e "${YELLOW}Warning: ESVO2 workspace not found at $ESVO2_WS${NC}"
    echo -e "${YELLOW}Installing ESVO2...${NC}"
    echo ""

    # Clone and build ESVO2
    mkdir -p "$ESVO2_WS/src"
    cd "$ESVO2_WS/src"

    if [ ! -d "ESVO2" ]; then
        git clone https://github.com/NAIL-HNU/ESVO2.git
    fi

    cd "$ESVO2_WS"

    # Source ROS
    source /opt/ros/noetic/setup.bash

    # Build
    catkin_make

    echo -e "${GREEN}✓ ESVO2 installed${NC}"
fi

# Source ESVO2 workspace
source /opt/ros/noetic/setup.bash
source "$ESVO2_WS/devel/setup.bash"

# Convert DSEC data to rosbag format for ESVO2
echo -e "${GREEN}Converting DSEC data to rosbag format...${NC}"

CONVERTED_BAG="$OUTPUT_DIR/$SEQUENCE_NAME/esvo2_input.bag"

python3 << EOF
import sys
sys.path.append('${PWD}/scripts/preprocessing')
from dsec_to_rosbag import convert_dsec_to_esvo2_bag

convert_dsec_to_esvo2_bag(
    events_left='$EVENTS_LEFT',
    events_right='$EVENTS_RIGHT',
    imu_data='$IMU_DATA',
    calibration='$CALIBRATION',
    output_bag='$CONVERTED_BAG'
)
EOF

if [ ! -f "$CONVERTED_BAG" ]; then
    echo -e "${RED}Error: Failed to convert DSEC data to rosbag${NC}"
    exit 1
fi

echo -e "${GREEN}✓ Converted to rosbag: $CONVERTED_BAG${NC}"

# Create ESVO2 configuration
CONFIG_FILE="$OUTPUT_DIR/$SEQUENCE_NAME/esvo2_config.yaml"

cat > "$CONFIG_FILE" << EOF
# ESVO2 Configuration for DSEC Dataset

# Event camera topics
events_left_topic: "/dvs/left/events"
events_right_topic: "/dvs/right/events"
imu_topic: "/imu/data"

# Camera parameters (from DSEC calibration)
image_width: 640
image_height: 480

# Mapping parameters
mapping:
  INIT_SGM_DP_NUM_Threshold: 500
  IEVP: false
  VERBOSE: false

# Tracking parameters
tracking:
  BATCH_SIZE: 200
  MAX_ITERATION: 10
  tracking_rate_hz: 200

# Output
save_trajectory: true
trajectory_format: "TUM"
output_path: "$OUTPUT_DIR/$SEQUENCE_NAME/trajectory.txt"
EOF

echo -e "${GREEN}✓ Created ESVO2 configuration${NC}"

# Run ESVO2
echo -e "${GREEN}Launching ESVO2...${NC}"

roslaunch esvo2_core system_dsec.launch \
    config_file:="$CONFIG_FILE" \
    rviz:=false &

ROSLAUNCH_PID=$!

sleep 5  # Wait for ESVO2 to initialize

# Play converted rosbag
rosbag play "$CONVERTED_BAG" --clock -r 0.5  # Play at half speed for stability

# Wait for processing
sleep 5

# Stop ESVO2
kill $ROSLAUNCH_PID

# Check if trajectory was generated
TRAJECTORY_FILE="$OUTPUT_DIR/$SEQUENCE_NAME/trajectory.txt"

if [ -f "$TRAJECTORY_FILE" ]; then
    echo -e "${GREEN}✓ Trajectory generated: $TRAJECTORY_FILE${NC}"
else
    echo -e "${YELLOW}Warning: Trajectory file not found${NC}"
    echo "ESVO2 may have saved trajectory in a different location"
fi

echo ""
echo -e "${GREEN}======================================================================"
echo "ESVO2 processing completed!"
echo "======================================================================${NC}"
echo "Output: $OUTPUT_DIR/$SEQUENCE_NAME"
echo ""
