# DSEC Event Camera Odometry Evaluation

이 프로젝트는 DSEC 데이터셋을 활용하여 stereo event camera의 odometry 성능을 평가합니다. LiDAR와 RTK GNSS 센서를 통해 생성한 ground truth pose와 event camera 기반 odometry를 비교하여 정량적 성능 분석을 수행합니다.

## 개요

### 목표
- **DSEC 데이터셋**을 기반으로 stereo event camera의 odometry 성능 평가
- **Ground Truth 생성**: Velodyne VLP-16 LiDAR + U-Blox RTK GNSS 융합 (LIO-SLAM)
- **Event Odometry 추정**: ESVO2 등 최신 event camera odometry 알고리즘 활용
- **정량적 평가**: ATE, RPE 등 표준 메트릭을 통한 성능 비교

### 주요 센서

| 센서 | 사양 | 용도 |
|------|------|------|
| Prophesee Gen3.1M Event Camera | 640×480, Stereo | Odometry 추정 |
| Velodyne VLP-16 LiDAR | 16채널, 10Hz, ±3cm 정밀도 | GT Pose 생성 |
| U-Blox RTK GNSS | 10Hz, ±1cm 위치 정밀도 | GT Pose 보정 |
| IMU | - | Sensor Fusion |

## 프로젝트 구조

```
desc/
├── data/                          # 데이터 저장
│   ├── raw/                       # 원본 DSEC 데이터
│   ├── processed/                 # 전처리된 센서 데이터
│   ├── gt_pose/                   # Ground truth poses
│   └── event_pose/                # Event camera odometry 결과
├── scripts/                       # 실행 스크립트
│   ├── download/                  # 데이터셋 다운로드
│   ├── preprocessing/             # 데이터 전처리
│   ├── gt_generation/             # GT pose 생성
│   ├── event_odom/                # Event odometry 실행
│   └── evaluation/                # 평가 스크립트
├── src/                           # 소스 코드
│   ├── gt_pose/                   # GT pose 생성 모듈
│   ├── evaluation/                # 평가 메트릭
│   ├── visualization/             # 시각화 도구
│   └── utils/                     # 유틸리티 함수
├── configs/                       # 설정 파일
├── results/                       # 평가 결과
│   ├── plots/                     # 시각화 결과
│   └── metrics/                   # 정량적 메트릭
├── docs/                          # 문서
├── requirements.txt               # Python 의존성
└── run_evaluation.py              # 메인 파이프라인
```

## 설치

### 1. 필수 요구사항

- **OS**: Ubuntu 20.04 LTS (권장)
- **Python**: 3.8 이상
- **ROS**: ROS Noetic
- **CUDA**: 11.0 이상 (GPU 가속용, 선택사항)

### 2. 의존성 설치

```bash
# 시스템 패키지
sudo apt-get update
sudo apt-get install -y \
    python3-pip \
    wget unzip \
    ros-noetic-desktop-full \
    ros-noetic-velodyne \
    libboost-all-dev \
    libeigen3-dev \
    libopencv-dev

# Python 패키지
pip3 install -r requirements.txt
```

### 3. ROS 워크스페이스 설정

```bash
# ROS 환경 설정
source /opt/ros/noetic/setup.bash

# catkin 워크스페이스 생성
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### 4. LIO-SLAM 설치 (FAST-LIO 권장)

```bash
cd ~/catkin_ws/src

# FAST-LIO 클론
git clone https://github.com/hku-mars/FAST_LIO.git

# 의존성 설치
cd FAST_LIO
git submodule update --init --recursive

# 빌드
cd ~/catkin_ws
catkin_make

# 환경 설정
source devel/setup.bash
```

### 5. ESVO2 설치

```bash
# ESVO2 워크스페이스 생성
mkdir -p ~/esvo2_ws/src
cd ~/esvo2_ws/src

# ESVO2 클론
git clone https://github.com/NAIL-HNU/ESVO2.git

# 빌드
cd ~/esvo2_ws
catkin_make

# 환경 설정
source devel/setup.bash
```

## 사용 방법

### 빠른 시작 (전체 파이프라인)

```bash
# 전체 평가 파이프라인 실행
python3 run_evaluation.py --sequence zurich_city_01_a

# 특정 단계만 실행
python3 run_evaluation.py --sequence zurich_city_01_a --steps extract evaluate visualize

# 데이터 다운로드 생략 (이미 다운로드된 경우)
python3 run_evaluation.py --sequence zurich_city_01_a --skip-download
```

### 단계별 실행

#### 1. DSEC 데이터셋 다운로드

```bash
python3 scripts/download/download_dsec.py \
    --sequences zurich_city_01_a \
    --modalities all \
    --output-dir data/raw
```

#### 2. 센서 데이터 추출

```bash
python3 scripts/preprocessing/extract_rosbag.py \
    data/raw/zurich_city_01_a/lidar_imu.bag \
    --output-dir data/processed/zurich_city_01_a
```

#### 3. Ground Truth Pose 생성

```bash
# LIO-SLAM 실행
./scripts/gt_generation/run_lio_slam.sh \
    -s zurich_city_01_a \
    -b data/raw/zurich_city_01_a/lidar_imu.bag \
    -o data/gt_pose \
    -t fast_lio

# LiDAR-GNSS 융합
python3 src/gt_pose/lidar_gnss_fusion.py \
    --lidar-odom data/gt_pose/zurich_city_01_a/lidar_odometry.json \
    --gnss-data data/processed/zurich_city_01_a/gnss/gnss_data.json \
    --output data/gt_pose/zurich_city_01_a/ground_truth.txt
```

#### 4. Event Camera Odometry 실행

```bash
./scripts/event_odom/run_esvo2.sh \
    -s zurich_city_01_a \
    -l data/raw/zurich_city_01_a/events/left/events.h5 \
    -r data/raw/zurich_city_01_a/events/right/events.h5 \
    -i data/processed/zurich_city_01_a/imu/imu_data.json \
    -c data/raw/zurich_city_01_a/calibration.yaml \
    -o data/event_pose
```

#### 5. 평가 및 비교

```bash
python3 src/evaluation/trajectory_metrics.py \
    --gt data/gt_pose/zurich_city_01_a/ground_truth.txt \
    --est data/event_pose/zurich_city_01_a/trajectory.txt \
    --output results/zurich_city_01_a/metrics/evaluation_results.json
```

#### 6. 시각화

```bash
python3 src/visualization/plot_trajectories.py \
    --gt data/gt_pose/zurich_city_01_a/ground_truth.txt \
    --est data/event_pose/zurich_city_01_a/trajectory.txt \
    --metrics results/zurich_city_01_a/metrics/evaluation_results.json \
    --output-dir results/zurich_city_01_a/plots
```

## 평가 메트릭

### ATE (Absolute Trajectory Error)
- **정의**: 전체 궤적에 대한 절대 위치 오차
- **계산**: SE(3) 정렬 후 각 포즈의 위치 오차 측정
- **출력**: RMSE, Mean, Median, Std, Min, Max

### RPE (Relative Pose Error)
- **정의**: 연속된 포즈 간의 상대 오차
- **계산**: 시간 델타(Δt)에 대한 상대 변위 오차
- **출력**: Translation/Rotation RMSE

### 출력 형식

```json
{
  "ate": {
    "translation": {
      "rmse": 0.1234,
      "mean": 0.1100,
      "median": 0.0950,
      "std": 0.0450,
      "min": 0.0010,
      "max": 0.5678
    },
    "rotation": {
      "rmse": 0.0234,
      "mean": 0.0210,
      ...
    }
  },
  "rpe": {
    ...
  }
}
```

## 시각화

생성되는 시각화:

1. **trajectory_2d.png**: 2D 궤적 비교 (Top-down view)
2. **trajectory_3d.png**: 3D 궤적 비교
3. **error_analysis.png**: 시간에 따른 오차 분석
4. **error_heatmap.png**: 궤적 상의 오차 히트맵
5. **metrics_summary.png**: 평가 메트릭 요약

## 설정 파일

`configs/evaluation_config.json` 예제:

```json
{
  "sequence": "zurich_city_01_a",
  "skip_download": false,
  "slam_type": "fast_lio",
  "use_lio_slam": true,
  "align_trajectories": true,
  "rpe_delta": 1.0,
  "lidar_topic": "/velodyne_points",
  "imu_topic": "/imu/data",
  "gnss_topic": "/gps/fix",
  "stop_on_error": true
}
```

사용:
```bash
python3 run_evaluation.py --config configs/evaluation_config.json
```

## DSEC 데이터셋 시퀀스

사용 가능한 시퀀스:

- zurich_city_01_a, zurich_city_01_b, zurich_city_01_c
- zurich_city_02_a, zurich_city_02_c, zurich_city_02_d, zurich_city_02_e
- zurich_city_03_a
- zurich_city_04_a, zurich_city_04_b, zurich_city_04_c, zurich_city_04_d, zurich_city_04_e, zurich_city_04_f
- zurich_city_05_a, zurich_city_05_b

각 시퀀스는 다양한 조명 조건과 주행 시나리오를 포함합니다.

## 트러블슈팅

### ROS 관련 문제

```bash
# ROS 환경이 설정되지 않은 경우
source /opt/ros/noetic/setup.bash

# rosbag 재생 문제
roscore  # 별도 터미널에서 실행
rosbag play --clock your_bag.bag
```

### LIO-SLAM 빌드 오류

```bash
# 의존성 재설치
sudo apt-get install -y ros-noetic-pcl-ros ros-noetic-eigen-conversions

# 워크스페이스 클린 빌드
cd ~/catkin_ws
catkin_make clean
catkin_make
```

### ESVO2 실행 문제

```bash
# dvs_msgs 패키지 설치 확인
pip3 install --extra-index-url https://rospypi.github.io/simple/ dvs-msgs

# 환경 변수 확인
echo $ROS_PACKAGE_PATH
```

## 참고 자료

### 데이터셋
- **DSEC**: [https://dsec.ifi.uzh.ch/](https://dsec.ifi.uzh.ch/)
- **논문**: Gehrig et al., "DSEC: A Stereo Event Camera Dataset for Driving Scenarios", RAL 2021

### 알고리즘
- **ESVO2**: [https://github.com/NAIL-HNU/ESVO2](https://github.com/NAIL-HNU/ESVO2)
- **FAST-LIO**: [https://github.com/hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO)
- **LIO-SAM**: [https://github.com/TixiaoShan/LIO-SAM](https://github.com/TixiaoShan/LIO-SAM)

### 평가 도구
- **evo**: [https://github.com/MichaelGrupp/evo](https://github.com/MichaelGrupp/evo)

## 라이센스

이 프로젝트는 MIT 라이센스를 따릅니다.

## 기여

기여를 환영합니다! Pull Request를 통해 개선사항을 제안해주세요.

## 문의

- 이슈: GitHub Issues
- 이메일: [your-email@example.com]

## 인용

이 프로젝트를 사용하시는 경우 다음을 인용해주세요:

```bibtex
@article{gehrig2021dsec,
  title={DSEC: A Stereo Event Camera Dataset for Driving Scenarios},
  author={Gehrig, Mathias and Aarents, Willem and Gehrig, Daniel and Scaramuzza, Davide},
  journal={IEEE Robotics and Automation Letters},
  year={2021}
}
```
